"""Python half of the "channel" stream: a named float64 vector with a sample ring
(src/common/sensor_ipc.h, ipc::ChannelConfig, data type 5, format 2).

Layout after the 72-byte DataHeader:
    ChannelConfig (128 B)
    ring_capacity x record {u64 sample_index (1-based), u64 stamp_ns, f64 values[count]}
    names (UTF-8, '\\n'-separated)
Sample i is in slot (i - 1) % ring_capacity.

Godot -> ROS channels are registered (stream_type "channel") and read with IpcStream +
parse_channel(), which returns every sample still in the ring. ROS -> Godot channels are
written by ChannelWriter into a segment the bridge owns (/godot_ipc_<bridge
session>_<ipc_id>); ChannelSubscriberROS in Godot finds the freshest one by scanning
shm_dir and uses its newest sample.
"""

import fcntl
import mmap
import os
import re
import struct
import time
from pathlib import Path

from godot_bridge.ipc_registry import (ABI_VERSION, DATA_HEADER, DATA_HEADER_SIZE,
                                       ipc_data_name, process_session_id)

DATA_CHANNEL = 5
CHANNEL_FORMAT = 2
CHANNEL_FLAG_LOCAL_TIME = 2
CHANNEL_CONFIG = struct.Struct("<32sIIQQI68x")    # ipc::ChannelConfig, 128 bytes
RECORD_HEADER = struct.Struct("<QQ")              # sample_index, stamp_ns
assert CHANNEL_CONFIG.size == 128


def record_size(count):
    return RECORD_HEADER.size + 8 * count


def parse_channel(frame):
    """Decode an IpcStream frame of a channel segment, or None if it is not one.

    Returns schema, names, flags and `samples`: [(sample_index, stamp_ns, values)] of
    every filled ring slot, oldest first.
    """
    if frame is None or frame["data_type"] != DATA_CHANNEL:
        return None
    if frame["format"] != CHANNEL_FORMAT:
        raise ValueError(f"channel format {frame['format']}, expected {CHANNEL_FORMAT} "
                         "(rebuild the GDExtensions: pixi run build)")
    payload = frame["payload"]
    schema, count, names_bytes, write_ns, sample_count, ring = CHANNEL_CONFIG.unpack_from(payload, 0)
    names_at = CHANNEL_CONFIG.size + ring * record_size(count)
    if count != frame["max_points"] or ring < 1 or names_at + names_bytes > len(payload):
        raise ValueError("channel segment is inconsistent")
    names = bytes(payload[names_at:names_at + names_bytes]).decode("utf-8").split("\n") if count else []
    if len(names) != count:
        raise ValueError(f"channel has {count} values but {len(names)} names")
    value_fmt = struct.Struct(f"<{count}d")
    samples = []
    for slot in range(min(ring, sample_count)):
        at = CHANNEL_CONFIG.size + slot * record_size(count)
        index, stamp = RECORD_HEADER.unpack_from(payload, at)
        if index:
            samples.append((index, stamp, value_fmt.unpack_from(payload, at + RECORD_HEADER.size)))
    samples.sort(key=lambda r: r[0])
    return {
        "schema": schema.split(b"\0", 1)[0].decode("utf-8"),
        "names": names,
        "samples": samples,
        "local_time": bool(frame["flags"] & CHANNEL_FLAG_LOCAL_TIME),
        "sample_count": sample_count,
        "ring_capacity": ring,
        "write_monotonic_ns": write_ns,
    }


class ChannelWriter:
    """Writes a ROS -> Godot channel into a segment owned by this process.

    The segment is unlinked on close(), so Godot sees the writer disappear. Segments of
    the same ipc_id left behind by dead processes are removed on construction.
    """

    def __init__(self, ipc_id, schema, names, shm_dir="/dev/shm", ring_capacity=4):
        if len(schema.encode()) >= 32:
            raise ValueError("schema must be shorter than 32 bytes")
        self.names = tuple(names)
        self.count = len(self.names)
        names_block = "\n".join(self.names).encode("utf-8")
        self.shm_dir = Path(shm_dir)
        self._remove_dead_writers(ipc_id)
        self.path = self.shm_dir / ipc_data_name(ipc_id).lstrip("/")
        self.ring = max(1, int(ring_capacity))
        self.size = DATA_HEADER_SIZE + CHANNEL_CONFIG.size + self.ring * record_size(self.count) + len(names_block)
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR | os.O_TRUNC, 0o666)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            os.ftruncate(self.fd, self.size)
            self.mapping = mmap.mmap(self.fd, self.size, access=mmap.ACCESS_WRITE)
        except BaseException:
            os.close(self.fd)
            self.fd = None
            raise
        self.schema = schema.encode("utf-8")
        self.sequence = 0
        self.sample_count = 0
        names_at = DATA_HEADER_SIZE + CHANNEL_CONFIG.size + self.ring * record_size(self.count)
        self.mapping[names_at:names_at + len(names_block)] = names_block
        self.names_bytes = len(names_block)
        self._pack_header(0, 0)
        CHANNEL_CONFIG.pack_into(self.mapping, DATA_HEADER_SIZE, self.schema, self.count,
                                 self.names_bytes, 0, 0, self.ring)

    def _remove_dead_writers(self, ipc_id):
        pattern = re.compile(rf"^godot_ipc_([0-9]+)_([0-9]+)_{re.escape(ipc_id)}$")
        for path in self.shm_dir.glob(f"godot_ipc_*_{ipc_id}"):
            match = pattern.match(path.name)
            if match and process_session_id(int(match.group(1))) != f"{match.group(1)}_{match.group(2)}":
                try:
                    path.unlink()
                except OSError:
                    pass

    def _pack_header(self, sequence, stamp_ns):
        payload = self.size - DATA_HEADER_SIZE
        DATA_HEADER.pack_into(self.mapping, 0, b"GDIPCDAT", ABI_VERSION, DATA_HEADER_SIZE, sequence,
                              stamp_ns, payload, payload, 0, DATA_CHANNEL, 0, 0, CHANNEL_FORMAT,
                              min(self.sample_count, self.ring), self.count, 0)

    def write(self, values, stamp_ns):
        """Publish one sample (seqlock: odd sequence while writing, even when complete)."""
        if len(values) != self.count:
            raise ValueError(f"expected {self.count} values, got {len(values)}")
        writing = self.sequence + 1
        struct.pack_into("<Q", self.mapping, 16, writing)
        self.sample_count += 1
        at = DATA_HEADER_SIZE + CHANNEL_CONFIG.size + ((self.sample_count - 1) % self.ring) * record_size(self.count)
        RECORD_HEADER.pack_into(self.mapping, at, self.sample_count, int(stamp_ns))
        struct.pack_into(f"<{self.count}d", self.mapping, at + RECORD_HEADER.size, *(float(v) for v in values))
        CHANNEL_CONFIG.pack_into(self.mapping, DATA_HEADER_SIZE, self.schema, self.count,
                                 self.names_bytes, time.monotonic_ns(), self.sample_count, self.ring)
        self._pack_header(writing, int(stamp_ns))         # header fields, still odd
        self.sequence = writing + 1
        struct.pack_into("<Q", self.mapping, 16, self.sequence)   # release: even = complete

    def close(self):
        if self.fd is None:
            return
        try:
            self.mapping.close()
        finally:
            try:
                os.unlink(self.path)
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None
