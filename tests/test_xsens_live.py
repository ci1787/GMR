import socket
import struct

import numpy as np

from general_motion_retargeting.utils.xsens_live import XsensUDPReceiver


def _packet(sample, parts, *, fragment=0x80, avatar=0):
    payload = b"".join(
        struct.pack(">I7f", segment, x, 0, 1, 2, 0, 0, 0) for segment, x in parts
    )
    header = bytearray(b"MXTP02" + bytes(18))
    struct.pack_into(">I", header, 6, sample)
    header[10] = fragment
    header[11] = len(parts)
    header[16] = avatar
    header[17] = 23
    struct.pack_into(">H", header, 22, len(payload))
    return bytes(header) + payload


def test_receives_latest_complete_pose_over_udp():
    with (
        XsensUDPReceiver("127.0.0.1", 0, {"Pelvis", "Head"}) as receiver,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
    ):
        sender.sendto(_packet(100, [(1, 1)], avatar=1), receiver.address)
        sender.sendto(_packet(100, [(7, 2)], fragment=0x81), receiver.address)
        assert receiver.receive() is None

        sender.sendto(_packet(100, [(1, 1)], fragment=0), receiver.address)
        frame = receiver.receive()
        assert frame.sample == 100
        np.testing.assert_allclose(frame.poses["Pelvis"][0], (1, 0, 1))
        np.testing.assert_allclose(frame.poses["Head"][1], (1, 0, 0, 0))

        sender.sendto(_packet(102, [(1, 4), (7, 5)])[:-1], receiver.address)
        sender.sendto(_packet(101, [(1, 2), (7, 3)]), receiver.address)
        sender.sendto(_packet(103, [(1, 6), (7, 7)]), receiver.address)
        sender.sendto(_packet(100, [(1, 1), (7, 2)]), receiver.address)
        assert receiver.receive().sample == 103
        assert receiver.receive(timeout=0) is None
