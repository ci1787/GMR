#!/usr/bin/env python3
"""Retarget a live Xsens MVN UDP stream to a GMR robot."""

import argparse
import pickle
import signal
import time
from pathlib import Path

import numpy as np
from rich import print
from scipy.spatial.transform import Rotation

from general_motion_retargeting import IK_CONFIG_DICT, RobotMotionViewer
from general_motion_retargeting import GeneralMotionRetargeting as GMR
from general_motion_retargeting.utils.xsens_live import XsensUDPReceiver


def main():
    parser = argparse.ArgumentParser(
        description="Retarget Xsens MVN Position + Orientation (Quaternion) over UDP",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--bind", default="0.0.0.0", help="Local IPv4 address")
    parser.add_argument("--port", type=int, default=9763, help="Local UDP port")
    parser.add_argument("--source-ip", help="Accept packets only from this sender IP")
    parser.add_argument("--avatar-id", type=int, default=0, help="MVN avatar ID")
    parser.add_argument("--fps", type=int, default=60, help="MVN stream rate")
    parser.add_argument(
        "--robot", choices=sorted(IK_CONFIG_DICT["xsens_mvn"]), default="unitree_g1"
    )
    parser.add_argument("--human_height", type=float, help="Performer height in meters")
    parser.add_argument(
        "--no-viewer", action="store_true", help="Run without MuJoCo UI"
    )
    parser.add_argument("--record_video", action="store_true")
    parser.add_argument("--video_path", default="videos/xsens_live.mp4")
    parser.add_argument("--rate_limit", action="store_true", help="Pace viewer updates")
    parser.add_argument("--save_dir", type=Path, help="Directory for xsens_live.pkl")
    args = parser.parse_args()

    if not 0 <= args.avatar_id <= 255 or not 1 <= args.port <= 65535:
        parser.error("Use an avatar ID from 0 to 255 and a UDP port from 1 to 65535")
    if args.fps < 1 or (
        args.human_height is not None
        and (not np.isfinite(args.human_height) or args.human_height <= 0)
    ):
        parser.error("The stream rate and performer height must be positive")
    if args.no_viewer and args.record_video:
        parser.error("--record_video requires the MuJoCo viewer")

    running = True

    def stop(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    retargeter = GMR(
        src_human="xsens_mvn",
        tgt_robot=args.robot,
        actual_human_height=args.human_height,
        damping=1.0,
        use_velocity_limit=args.robot != "i3",
        verbose=False,
    )

    viewer = None
    recorded = []
    heading = None
    origin = np.zeros(3)
    sender = None
    processed = 0
    last_report = time.monotonic()
    reported_frames = 0
    last_pose_at = None
    try:
        with XsensUDPReceiver(
            args.bind,
            args.port,
            retargeter.human_scale_table,
            avatar_id=args.avatar_id,
            source_ip=args.source_ip,
        ) as receiver:
            print(
                f"Waiting for Xsens MXTP02 on UDP {args.bind}:{args.port} (avatar {args.avatar_id})"
            )
            if not args.no_viewer:
                viewer = RobotMotionViewer(
                    robot_type=args.robot,
                    motion_fps=args.fps,
                    record_video=args.record_video,
                    video_path=args.video_path,
                )

            while running and (viewer is None or viewer.viewer.is_running()):
                frame = receiver.receive()
                now = time.monotonic()
                if frame is None:
                    if last_pose_at is not None and now - last_pose_at > 1.0:
                        print("Xsens stream paused. Waiting for a new pose...")
                        last_pose_at = None
                    continue

                if last_pose_at is None or frame.sender != sender:
                    sender = frame.sender
                    print(f"Receiving Xsens poses from {sender[0]}:{sender[1]}")
                last_pose_at = now

                if heading is None:
                    pelvis, pelvis_quat = frame.poses[retargeter.human_root_name]
                    facing = Rotation.from_quat(pelvis_quat, scalar_first=True).apply(
                        [1, 0, 0]
                    )
                    heading = Rotation.from_euler(
                        "z", -np.arctan2(facing[1], facing[0])
                    )
                    if args.robot == "i3":
                        origin[:2] = pelvis[:2]

                human_frame = {
                    bone: (
                        heading.apply(position - origin),
                        (heading * Rotation.from_quat(quat, scalar_first=True)).as_quat(
                            scalar_first=True
                        ),
                    )
                    for bone, (position, quat) in frame.poses.items()
                }
                qpos = retargeter.retarget(human_frame)
                processed += 1

                if viewer is not None:
                    viewer.step(
                        root_pos=qpos[:3],
                        root_rot=qpos[3:7],
                        dof_pos=qpos[7:],
                        human_motion_data=retargeter.scaled_human_data,
                        rate_limit=args.rate_limit,
                    )
                if args.save_dir is not None:
                    recorded.append(qpos)
                if now - last_report >= 2.0:
                    rate = (processed - reported_frames) / (now - last_report)
                    print(
                        f"Retargeted {processed} poses | {rate:.1f} FPS | sample {frame.sample}"
                    )
                    last_report, reported_frames = now, processed
    finally:
        if args.save_dir is not None and recorded:
            args.save_dir.mkdir(parents=True, exist_ok=True)
            path = args.save_dir / "xsens_live.pkl"
            qpos = np.stack(recorded)
            with path.open("wb") as file:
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
                    file,
                )
            print(f"Saved {path}")
        if viewer is not None:
            viewer.close()
        print(f"Total retargeted: {processed}")


if __name__ == "__main__":
    main()
