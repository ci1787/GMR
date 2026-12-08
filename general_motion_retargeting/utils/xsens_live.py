"""Receive Xsens MVN position and quaternion datagrams (MXTP02)."""

import select
import socket
import struct
import time
from collections.abc import Collection
from dataclasses import dataclass

import numpy as np

_HEADER = struct.Struct(">6sIBBIBBBB2xH")
_SEGMENT = struct.Struct(">I7f")
MVN_SEGMENTS = (
    "Pelvis",
    "Spine",
    "Spine1",
    "Spine2",
    "Chest",
    "Neck",
    "Head",
    "Right_Shoulder",
    "Right_UpperArm",
    "Right_Forearm",
    "Right_Hand",
    "Left_Shoulder",
    "Left_UpperArm",
    "Left_Forearm",
    "Left_Hand",
    "Right_UpperLeg",
    "Right_LowerLeg",
    "Right_Foot",
    "Right_Toe",
    "Left_UpperLeg",
    "Left_LowerLeg",
    "Left_Foot",
    "Left_Toe",
)
HumanFrame = dict[str, tuple[np.ndarray, np.ndarray]]


@dataclass(frozen=True)
class MvnFrame:
    sample: int
    sender: tuple[str, int]
    poses: HumanFrame


class XsensUDPReceiver:
    def __init__(
        self,
        host: str,
        port: int,
        required_bodies: Collection[str],
        *,
        avatar_id: int = 0,
        source_ip: str | None = None,
    ):
        self.avatar_id = avatar_id
        self.source_ip = source_ip
        self.required_bodies = frozenset(required_bodies)
        if not self.required_bodies or not self.required_bodies.issubset(MVN_SEGMENTS):
            raise ValueError("The IK mapping must use known MVN body segments")
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind((host, port))
            self.socket.setblocking(False)
        except OSError:
            self.socket.close()
            raise
        self._last_frame: MvnFrame | None = None
        self._last_arrival = 0.0
        self._pending: dict[tuple[tuple[str, int], int], HumanFrame] = {}

    @property
    def address(self) -> tuple[str, int]:
        return self.socket.getsockname()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.socket.close()

    def receive(self, timeout: float = 0.2) -> MvnFrame | None:
        """Return the newest complete pose available, without queueing old poses."""
        if not select.select([self.socket], [], [], timeout)[0]:
            return None

        latest = None
        for _ in range(64):
            try:
                datagram, sender = self.socket.recvfrom(65535)
            except BlockingIOError:
                break
            frame = self._accept_pose(datagram, sender)
            if frame is not None:
                latest = frame
        return latest

    def _accept_pose(self, datagram: bytes, sender: tuple[str, int]) -> MvnFrame | None:
        if self.source_ip is not None and sender[0] != self.source_ip:
            return None
        if len(datagram) < _HEADER.size or not datagram.startswith(b"MXTP02"):
            return None
        _, sample, _, count, _, avatar, _, _, _, size = _HEADER.unpack_from(datagram)
        payload = memoryview(datagram)[_HEADER.size :]
        if avatar != self.avatar_id or len(payload) != count * _SEGMENT.size:
            return None
        # Older senders may leave the payload size field at zero.
        if not count or size not in (0, len(payload)):
            return None

        now = time.monotonic()
        if self._last_frame is not None:
            if now - self._last_arrival > 1.0:
                self._last_frame = None
                self._pending.clear()
            else:
                # The 32-bit counter wraps during long sessions.
                delta = (sample - self._last_frame.sample) & 0xFFFFFFFF
                if sender != self._last_frame.sender or not 0 < delta < 0x80000000:
                    return None

        poses = {}
        for segment_id, x, y, z, w, qx, qy, qz in _SEGMENT.iter_unpack(payload):
            if not 1 <= segment_id <= len(MVN_SEGMENTS):
                continue
            bone = MVN_SEGMENTS[segment_id - 1]
            if bone not in self.required_bodies:
                continue
            values = np.array([x, y, z, w, qx, qy, qz])
            norm = np.linalg.norm(values[3:])
            if not np.isfinite(values).all() or norm < 1e-8:
                return None
            poses[bone] = (values[:3], values[3:] / norm)

        if not poses:
            return None
        # Finger and prop packets can arrive separately. Emit once the segments
        # required by this IK mapping are available for the same sample.
        key = (sender, sample)
        assembled = self._pending.setdefault(key, {})
        assembled.update(poses)
        if len(self._pending) > 8:
            self._pending.pop(next(iter(self._pending)))
        if not self.required_bodies.issubset(assembled):
            return None

        self._pending.pop(key, None)
        self._last_frame = MvnFrame(sample, sender, assembled)
        self._last_arrival = now
        return self._last_frame
