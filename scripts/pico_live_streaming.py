#!/usr/bin/env python3
"""Retarget XRoboToolkit full-body poses or forward them to a GMR host."""

import argparse
import pickle
import socket
import struct
import time
from contextlib import contextmanager
from functools import partial
from itertools import chain
from pathlib import Path
from tempfile import NamedTemporaryFile

JOINT_COUNT = 24
POSE_SIZE = 7
# The relay preserves SDK metres and xyzw. A complete pose fits in one UDP datagram.
MAGIC = b"GMP1"
POSE_PACKET = struct.Struct(f"!4sQ{JOINT_COUNT * POSE_SIZE}f")


def read_sdk_pose(sdk):
    if not sdk.is_body_data_available():
        return None
    read_timestamp = sdk.get_body_timestamp_ns
    timestamp = read_timestamp()
    if timestamp <= 0:
        # Some PICO clients omit the timestamp inside Body but timestamp Tracking.
        read_timestamp = sdk.get_time_stamp_ns
        timestamp = read_timestamp()
        if timestamp <= 0:
            return None
    joints = sdk.get_body_joints_pose()
    if timestamp != read_timestamp():
        return None  # The SDK updated its cache between the two reads.
    if len(joints) != JOINT_COUNT or any(len(joint) != POSE_SIZE for joint in joints):
        return None
    return timestamp, tuple(chain.from_iterable(joints))


@contextmanager
def sdk_reader():
    try:
        import xrobotoolkit_sdk as sdk
    except ImportError as error:
        raise SystemExit(
            f"Cannot load XRoboToolkit SDK: {error}. Run with --with xrobotoolkit-sdk==1.1.0."
        ) from error
    try:
        sdk.init()
    except RuntimeError as error:
        raise SystemExit(
            f"Could not initialize XRoboToolkit PC Service: {error}"
        ) from error
    try:
        print(
            "Waiting for PICO Full body poses from XRoboToolkit PC Service", flush=True
        )
        yield partial(read_sdk_pose, sdk)
    finally:
        sdk.close()


def read_relay_pose(receiver):
    latest = None
    for _ in range(64):
        try:
            packet = receiver.recv(65535)
        except BlockingIOError:
            break
        if len(packet) != POSE_PACKET.size or not packet.startswith(MAGIC):
            continue
        _, timestamp, *joints = POSE_PACKET.unpack(packet)
        if latest is None or timestamp > latest[0]:
            latest = (timestamp, joints)
    return latest


@contextmanager
def udp_reader(address, port):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind((address, port))
        receiver.setblocking(False)
        print(f"Waiting for PICO pose relay on UDP {address}:{port}", flush=True)
        yield partial(read_relay_pose, receiver)


def poll_poses(read, fps):
    """Poll the latest pose and discard repeated snapshots and late packets."""
    last_timestamp = 0
    while True:
        now = time.monotonic()
        frame = read()
        if frame is not None and frame[0] > last_timestamp:
            last_timestamp = frame[0]
        else:
            frame = None
        yield frame
        time.sleep(max(0.0, 1 / fps - (time.monotonic() - now)))


def forward_poses(poses, host, port):
    destination = (socket.gethostbyname(host), port)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        count = 0
        for pose in poses:
            if pose is None:
                continue
            timestamp, joints = pose
            sender.sendto(POSE_PACKET.pack(MAGIC, timestamp, *joints), destination)
            count += 1
            if count == 1 or count % 120 == 0:
                print(f"Forwarded {count} PICO poses to {host}:{port}", flush=True)


def human_pose(flat_joints, required_joints):
    import numpy as np

    from general_motion_retargeting.xrobot_utils import XRobotStreamer

    raw = np.asarray(flat_joints).reshape(JOINT_COUNT, POSE_SIZE)
    rows = raw[[index for index, _ in required_joints]]
    norms = np.linalg.norm(rows[:, 3:], axis=1)
    if not np.isfinite(rows).all() or np.any(norms < 1e-8):
        return None
    poses = {
        name: [row[:3], row[[6, 3, 4, 5]] / norm]
        for (_, name), row, norm in zip(required_joints, rows, norms)
    }
    return XRobotStreamer.coordinate_transform_unity_data(poses)


class FloorAlignment:
    def __init__(self, model):
        self.model = model
        self.floor = model.geom("floor").id
        self.feet = []
        for side in ("left", "right"):
            ankle = model.body(f"{side}_ankle_roll_link")
            start = ankle.geomadr[0]
            stop = start + ankle.geomnum[0]
            self.feet.extend(
                geom
                for geom in range(start, stop)
                if model.geom_contype[geom] or model.geom_conaffinity[geom]
            )
        self.offset = None

    def vertical_shift(self, data):
        import mujoco

        clearance = min(
            mujoco.mj_geomDistance(self.model, data, self.floor, geom, 10.0, None)
            for geom in self.feet
        )
        if self.offset is None:
            self.offset = -clearance
        # Keep the standing reference, adding lift only to prevent penetration.
        return max(self.offset, -clearance)


def retarget_poses(poses, args):
    import numpy as np
    from scipy.spatial.transform import Rotation

    from general_motion_retargeting import GeneralMotionRetargeting as GMR
    from general_motion_retargeting import RobotMotionViewer
    from general_motion_retargeting.xrobot_utils import XRobotStreamer

    retargeter = GMR(
        src_human="xrobot",
        tgt_robot=args.robot,
        actual_human_height=args.human_height,
        verbose=False,
    )
    required_joints = [
        (XRobotStreamer.BODY_JOINT_NAMES.index(name), name)
        for name in retargeter.human_scale_table
    ]
    floor_alignment = FloorAlignment(retargeter.model)
    viewer = None
    origin = np.zeros(3)
    heading = None
    recorded = []
    count = 0
    last_pose = None
    try:
        if not args.no_viewer:
            viewer = RobotMotionViewer(robot_type=args.robot, motion_fps=args.fps)
        for frame in poses:
            if viewer is not None and not viewer.viewer.is_running():
                break
            joints = None if frame is None else human_pose(frame[1], required_joints)
            now = time.monotonic()
            if joints is None:
                if last_pose is not None and now - last_pose > 1.0:
                    print(
                        "PICO tracking paused. Waiting for a new full-body pose.",
                        flush=True,
                    )
                    last_pose = None
                continue
            if last_pose is None:
                print(f"Receiving PICO Full body poses for {args.robot}", flush=True)
            last_pose = now
            if heading is None:
                root = retargeter.human_root_name
                position, orientation = joints[root]
                origin[:2] = position[:2]
                facing = Rotation.from_quat(orientation, scalar_first=True)
                forward = (facing * retargeter.rot_offsets1[root]).apply([1, 0, 0])
                heading = Rotation.from_euler("z", -np.arctan2(forward[1], forward[0]))
            aligned = {
                name: (
                    heading.apply(pos - origin),
                    (heading * Rotation.from_quat(quat, scalar_first=True)).as_quat(
                        scalar_first=True
                    ),
                )
                for name, (pos, quat) in joints.items()
            }
            qpos = retargeter.retarget(aligned)
            vertical_shift = floor_alignment.vertical_shift(
                retargeter.configuration.data
            )
            qpos[2] += vertical_shift
            count += 1
            if args.save_dir is not None:
                recorded.append(qpos)
            if viewer is not None:
                viewer.step(
                    root_pos=qpos[:3],
                    root_rot=qpos[3:7],
                    dof_pos=qpos[7:],
                    human_motion_data=retargeter.scaled_human_data,
                    human_pos_offset=np.array([0.0, 0.0, vertical_shift]),
                    rate_limit=False,
                )
            if count % (args.fps * 2) == 0:
                print(f"Retargeted {count} PICO poses", flush=True)
    finally:
        if viewer is not None:
            viewer.close()
        if recorded:
            args.save_dir.mkdir(parents=True, exist_ok=True)
            path = args.save_dir / "pico_live.pkl"
            qpos = np.stack(recorded)
            output = NamedTemporaryFile(dir=path.parent, delete=False)
            temporary_path = Path(output.name)
            try:
                with output:
                    pickle.dump(
                        {
                            "fps": args.fps,
                            "root_pos": qpos[:, :3],
                            "root_rot": qpos[:, 3:7],
                            "root_rot_order": "wxyz",
                            "dof_pos": qpos[:, 7:],
                            "local_body_pos": None,
                            "link_body_list": None,
                        },
                        output,
                    )
                temporary_path.replace(path)
            finally:
                temporary_path.unlink(missing_ok=True)
            print(f"Saved {path}", flush=True)
        print(f"Total retargeted: {count}", flush=True)


def main():
    parser = argparse.ArgumentParser(
        description="Retarget PICO Full body poses through XRoboToolkit PC Service",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument(
        "--listen",
        nargs="?",
        const="0.0.0.0",
        metavar="IP",
        help="Receive the UDP relay",
    )
    transport.add_argument(
        "--forward", metavar="HOST", help="Relay SDK poses to a GMR computer over UDP"
    )
    parser.add_argument("--port", type=int, default=9764, help="UDP relay port")
    parser.add_argument("--fps", type=int, default=60, help="Maximum processing rate")
    parser.add_argument("--robot", choices=("i3", "unitree_g1"), default="i3")
    parser.add_argument("--human-height", type=float, help="Performer height in metres")
    parser.add_argument(
        "--no-viewer", action="store_true", help="Run without MuJoCo UI"
    )
    parser.add_argument("--save_dir", type=Path, help="Directory for pico_live.pkl")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.fps <= 0:
        parser.error("Use a port from 1 to 65535 and a positive FPS")
    if args.human_height is not None and not 0 < args.human_height < float("inf"):
        parser.error("Use a positive finite human height")

    source = (
        udp_reader(args.listen, args.port) if args.listen is not None else sdk_reader()
    )
    try:
        with source as read:
            poses = poll_poses(read, args.fps)
            if args.forward is not None:
                forward_poses(poses, args.forward, args.port)
            else:
                retarget_poses(poses, args)
    except KeyboardInterrupt:
        pass
    except OSError as error:
        parser.exit(1, f"PICO stream error: {error}\n")


if __name__ == "__main__":
    main()
