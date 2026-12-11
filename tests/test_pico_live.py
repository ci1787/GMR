import runpy
import socket
from pathlib import Path

import mujoco
import numpy as np
import pytest

from general_motion_retargeting import ROBOT_XML_DICT

pico = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / "scripts" / "pico_live_streaming.py")
)


class FakeSDK:
    def __init__(self, body_timestamps, tracking_timestamps=()):
        self.body_timestamps = iter(body_timestamps)
        self.tracking_timestamps = iter(tracking_timestamps)

    def is_body_data_available(self):
        return True

    def get_body_timestamp_ns(self):
        return next(self.body_timestamps)

    def get_time_stamp_ns(self):
        return next(self.tracking_timestamps)

    def get_body_joints_pose(self):
        return [(1, 2, 3, 0, 0, 0, 1)] * 24


def test_pico_sdk_snapshot_is_consistent_and_converted():
    read = pico["read_sdk_pose"]
    assert read(FakeSDK([1, 2])) is None
    timestamp, joints = read(FakeSDK([2, 2]))
    assert timestamp == 2
    pose = pico["human_pose"](joints, [(0, "Pelvis"), (7, "Left_Ankle")])
    expected_rotation = [np.sqrt(0.5), np.sqrt(0.5), 0, 0]
    for position, quaternion in pose.values():
        np.testing.assert_allclose(position, [1, -3, 2])
        np.testing.assert_allclose(quaternion, expected_rotation)
    invalid = (1, 2, 3, 0, 0, 0, 0) + joints[7:]
    assert pico["human_pose"](invalid, [(0, "Pelvis")]) is None


def test_pico_sdk_uses_tracking_timestamp_when_body_timestamp_is_missing():
    read = pico["read_sdk_pose"]
    assert read(FakeSDK([0], [0])) is None
    assert read(FakeSDK([0], [1, 2])) is None
    assert read(FakeSDK([0], [2, 2])) == (2, (1, 2, 3, 0, 0, 0, 1) * 24)


@pytest.mark.parametrize("robot", ["i3", "unitree_g1"])
def test_pico_floor_alignment_corrects_origin_and_preserves_raised_poses(robot):
    model = mujoco.MjModel.from_xml_path(str(ROBOT_XML_DICT[robot]))
    data = mujoco.MjData(model)
    alignment = pico["FloorAlignment"](model)

    for source_height_change, expected_clearance in [
        (0.0, 0.0),
        (0.2, 0.2),
        (-0.1, 0.0),
    ]:
        data.qpos[2] = model.qpos0[2] - 0.35 + source_height_change
        mujoco.mj_kinematics(model, data)
        data.qpos[2] += alignment.vertical_shift(data)
        mujoco.mj_kinematics(model, data)
        clearance = min(
            mujoco.mj_geomDistance(model, data, alignment.floor, foot, 10.0, None)
            for foot in alignment.feet
        )
        assert clearance == pytest.approx(expected_clearance, abs=1e-6)


def test_pico_udp_relay_takes_latest_and_discards_invalid_packets():
    magic = pico["MAGIC"]
    packet = pico["POSE_PACKET"]
    joints = (0, 1, 2, 0, 0, 0, 1) * 24
    with (
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
    ):
        receiver.bind(("127.0.0.1", 0))
        receiver.setblocking(False)
        sender.sendto(b"GMP1", receiver.getsockname())
        sender.sendto(packet.pack(magic, 2, *joints), receiver.getsockname())
        sender.sendto(packet.pack(magic, 1, *joints), receiver.getsockname())
        assert pico["read_relay_pose"](receiver) == (2, list(joints))
        assert pico["read_relay_pose"](receiver) is None
