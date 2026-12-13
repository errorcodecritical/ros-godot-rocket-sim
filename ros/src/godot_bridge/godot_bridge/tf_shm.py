"""Shared-memory protocol for the Godot <-> ROS 2 TF bridge.

This module owns the on-the-wire contract: ABI constants, frame packing and
the reader/writer classes that attach to the seqlock-based TF blocks. It is
transport-only and knows nothing about ROS, so both bridge directions reuse
the exact same block format (magic ``GDTFTREE``).

The ``ipc_registry`` API is consumed as-is and must not change.
"""

import fcntl
import math
import mmap
import os
import re
import struct
import time
from pathlib import Path

from godot_bridge.ipc_registry import cleanup_stale_sessions, ipc_data_name


ABI_VERSION = 3
MAX_FRAMES = 256
FRAME_NAME_SIZE = 64
STALE_TIMEOUT_NS = 2_000_000_000
MAGIC = b"GDTFTREE"
HEADER = struct.Struct("<8sIIQQII")
FRAME = struct.Struct("<64s64s128s7f4xQII")
SHM_SIZE = HEADER.size + MAX_FRAMES * FRAME.size
MAX_FRAME_NAME_BYTES = FRAME_NAME_SIZE - 1
IPC_ID_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,63}")


def _encoded_name(value):
    encoded = value.lstrip("/").encode("utf-8")
    if not encoded or len(encoded) > MAX_FRAME_NAME_BYTES or b"\0" in encoded:
        raise ValueError(f"TF frame name must be 1-{MAX_FRAME_NAME_BYTES} UTF-8 bytes")
    return encoded + bytes(FRAME_NAME_SIZE - len(encoded))


def _validated_ipc_id(ipc_id):
    if not IPC_ID_PATTERN.fullmatch(ipc_id):
        raise ValueError("ipc_id must use 1-63 ASCII letters, digits, '_' or '-'")
    return ipc_id


def pack_frames(frames):
    """Pack child-keyed (parent, topic, translation xyz, rotation xyzw, static)."""
    if len(frames) > MAX_FRAMES:
        raise ValueError(f"TF tree exceeds the {MAX_FRAMES}-frame shared-memory limit")

    records = bytearray()
    for child_frame in sorted(frames):
        parent_frame, topic_name, translation, rotation, is_static = frames[child_frame]
        if parent_frame == child_frame:
            continue
        values = tuple(float(value) for value in (*translation, *rotation))
        if len(values) != 7:
            raise ValueError("TF transform must contain 3 translation and 4 rotation values")
        if not all(math.isfinite(value) for value in values):
            raise ValueError("TF transform contains a non-finite value")
        encoded_topic = topic_name.encode("utf-8")
        if not encoded_topic or len(encoded_topic) > 127 or b"\0" in encoded_topic:
            raise ValueError("TF topic name must be 1-127 UTF-8 bytes")
        records.extend(
            FRAME.pack(
                _encoded_name(parent_frame),
                _encoded_name(child_frame),
                encoded_topic + bytes(128 - len(encoded_topic)),
                *values,
                0,
                int(bool(is_static)),
                0,
            )
        )
    return bytes(records), len(records) // FRAME.size


def unpack_frames(records_bytes):
    """Unpack records back into a child-keyed transform dict (reader side)."""
    frames = {}
    for offset in range(0, len(records_bytes), FRAME.size):
        record = FRAME.unpack_from(records_bytes, offset)
        parent = record[0].split(b"\0", 1)[0].decode("utf-8")
        child = record[1].split(b"\0", 1)[0].decode("utf-8")
        topic = record[2].split(b"\0", 1)[0].decode("utf-8")
        values = record[3:10]
        is_static = record[11]
        if (
            not parent
            or not child
            or not topic
            or parent == child
            or is_static not in (0, 1)
            or not all(math.isfinite(value) for value in values)
        ):
            continue
        frames[child] = (parent, topic, values[:3], values[3:7], bool(is_static))
    return frames


class SharedTfWriter:
    """Single-writer shared-memory publisher; the block remains named on close."""

    def __init__(self, ipc_id="tf_tree", shm_dir="/dev/shm"):
        self.ipc_id = _validated_ipc_id(ipc_id)
        self.path = Path(shm_dir) / ipc_data_name(ipc_id).lstrip("/")
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o666)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            os.ftruncate(self.fd, SHM_SIZE)
            self.mapping = mmap.mmap(self.fd, SHM_SIZE, access=mmap.ACCESS_WRITE)
        except BaseException:
            os.close(self.fd)
            self.fd = None
            raise
        self.sequence = 0
        self.publish({})

    def publish(self, frames):
        records, frame_count = pack_frames(frames)
        writing_sequence = self.sequence + 1
        struct.pack_into("<Q", self.mapping, 16, writing_sequence)
        self.mapping[HEADER.size : HEADER.size + len(records)] = records
        heartbeat_ns = time.monotonic_ns()
        HEADER.pack_into(
            self.mapping,
            0,
            MAGIC,
            ABI_VERSION,
            HEADER.size,
            writing_sequence,
            heartbeat_ns,
            frame_count,
            MAX_FRAMES,
        )
        self.sequence = writing_sequence + 1
        struct.pack_into("<Q", self.mapping, 16, self.sequence)

    def close(self):
        if self.fd is None:
            return
        try:
            self.publish({})
        finally:
            try:
                self.mapping.close()
            finally:
                fcntl.flock(self.fd, fcntl.LOCK_UN)
                os.close(self.fd)
                self.fd = None


class SharedTfReader:
    """Read a consistent snapshot from native TF publishers sharing one ipc_id."""

    def __init__(self, ipc_id="tf_tree", shm_dir="/dev/shm"):
        self.ipc_id = _validated_ipc_id(ipc_id)
        self.shm_dir = Path(shm_dir)
        self.pattern = re.compile(
            rf"^godot_ipc_[0-9]+_[0-9]+_{re.escape(ipc_id)}$"
        )
        self.last_cleanup = 0.0

    def read(self):
        now = time.monotonic()
        if now - self.last_cleanup >= 1.0:
            cleanup_stale_sessions(self.shm_dir)
            self.last_cleanup = now
        paths = sorted(
            path for path in self.shm_dir.iterdir() if self.pattern.fullmatch(path.name)
        )
        tf_paths = []
        for path in paths:
            try:
                with path.open("rb") as shared_file:
                    if shared_file.read(8) == MAGIC:
                        tf_paths.append(path)
            except FileNotFoundError:
                continue
        if not tf_paths:
            raise FileNotFoundError(
                f"no TF IPC blocks found for ipc_id={self.ipc_id}"
            )

        snapshots = []
        for path in tf_paths:
            try:
                snapshot = self._read_path(path)
            except TimeoutError:
                continue
            if snapshot is None:
                return None
            snapshots.append(snapshot)
        if not snapshots:
            raise TimeoutError(
                f"all TF IPC blocks for ipc_id={self.ipc_id} have stale heartbeats"
            )

        frames = {}
        for snapshot in snapshots:
            for child, transform in snapshot.items():
                if child in frames and frames[child] != transform:
                    raise ValueError(
                        f"conflicting TF frame {child!r} across active IPC blocks"
                    )
                frames[child] = transform
        return frames

    def _read_path(self, path):
        fd = os.open(path, os.O_RDONLY)
        try:
            if os.fstat(fd).st_size != SHM_SIZE:
                raise ValueError("TF shared-memory block has an invalid size")
            with mmap.mmap(fd, SHM_SIZE, access=mmap.ACCESS_READ) as mapping:
                header = HEADER.unpack_from(mapping)
                if (
                    header[0] != MAGIC
                    or header[1] != ABI_VERSION
                    or header[2] != HEADER.size
                    or header[6] != MAX_FRAMES
                    or header[5] > MAX_FRAMES
                ):
                    raise ValueError("TF shared-memory header is invalid or unsupported")
                sequence = header[3]
                if sequence & 1:
                    return None
                heartbeat_ns = header[4]
                if (
                    heartbeat_ns == 0
                    or time.monotonic_ns() < heartbeat_ns
                    or time.monotonic_ns() - heartbeat_ns > STALE_TIMEOUT_NS
                ):
                    raise TimeoutError(
                        f"TF IPC block for ipc_id={self.ipc_id} has a stale heartbeat"
                    )
                count = header[5]
                records = mapping[HEADER.size : HEADER.size + count * FRAME.size]
                if struct.unpack_from("<Q", mapping, 16)[0] != sequence:
                    return None
                frames = unpack_frames(records)
                if struct.unpack_from("<Q", mapping, 16)[0] != sequence:
                    return None
                return frames
        finally:
            os.close(fd)