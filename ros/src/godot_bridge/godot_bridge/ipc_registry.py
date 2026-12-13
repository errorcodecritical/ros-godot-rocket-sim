"""Reader helpers for the versioned Godot IPC shared-memory protocol."""

import fcntl
import mmap
import os
import re
import struct
from pathlib import Path


ABI_VERSION = 2
DATA_CAMERA = 1
DATA_LIDAR = 2
DATA_IMU = 3
DATA_CLOCK = 4
IPC_ACTIVE = 1
FLAG_INVALID = 1
REGISTRY_HEADER = struct.Struct("<8sIIQ48sQII")
IPC_DESCRIPTOR = struct.Struct("<64s16s128s128s64sII")
DATA_HEADER = struct.Struct("<8sIIQQ10I")
DATA_HEADER_SIZE = DATA_HEADER.size


def _decode(value):
    return value.split(b"\0", 1)[0].decode("utf-8", errors="strict")


def process_session_id(process_id):
    try:
        stat = Path(f"/proc/{process_id}/stat").read_text()
    except (FileNotFoundError, PermissionError, OSError):
        return None
    command_end = stat.rfind(")")
    if command_end < 0:
        return None
    fields = stat[command_end + 2 :].split()
    if len(fields) <= 19:
        return None
    return f"{process_id}_{fields[19]}"


def ipc_data_name(ipc_id, session_id=None):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,63}", ipc_id):
        raise ValueError("ipc_id must use 1-63 ASCII letters, digits, '_' or '-'")
    if session_id is None:
        session_id = process_session_id(os.getpid())
    if session_id is None:
        raise RuntimeError("could not determine the current process session ID")
    return f"/godot_ipc_{session_id}_{ipc_id}"


def cleanup_stale_sessions(shm_dir="/dev/shm"):
    """Unlink only this protocol's segments for verified-dead processes."""
    root = Path(shm_dir)
    removed = 0
    for path in root.glob("godot_ipc_registry_*"):
        try:
            with path.open("r+b") as registry_file:
                fcntl.flock(registry_file, fcntl.LOCK_EX)
                try:
                    prefix = registry_file.read(REGISTRY_HEADER.size)
                    if len(prefix) != REGISTRY_HEADER.size:
                        continue
                    (
                        magic,
                        abi_version,
                        header_size,
                        process_id,
                        session_id_raw,
                        _generation,
                        entry_count,
                        _reserved,
                    ) = REGISTRY_HEADER.unpack(prefix)
                    session_id = _decode(session_id_raw)
                    if (
                        magic != b"GDIPCREG"
                        or abi_version != ABI_VERSION
                        or not re.fullmatch(r"[0-9]+_[0-9]+", session_id)
                        or session_id.split("_", 1)[0] != str(process_id)
                        or header_size != registry_file.seek(0, os.SEEK_END)
                        or entry_count > 128
                    ):
                        continue
                    try:
                        actual_session_id = process_session_id(process_id)
                    except (ProcessLookupError, PermissionError, OSError):
                        continue
                    if actual_session_id is not None and actual_session_id == session_id:
                        continue
                    if actual_session_id is None:
                        try:
                            os.kill(process_id, 0)
                        except ProcessLookupError:
                            pass
                        except (PermissionError, OSError):
                            continue
                        else:
                            continue

                    for segment in root.glob(f"godot_ipc_{session_id}_*"):
                        try:
                            segment.unlink()
                            removed += 1
                        except FileNotFoundError:
                            pass
                    try:
                        path.unlink()
                        removed += 1
                    except FileNotFoundError:
                        pass
                finally:
                    fcntl.flock(registry_file, fcntl.LOCK_UN)
        except (FileNotFoundError, PermissionError, OSError, UnicodeDecodeError, struct.error):
            continue
    return removed


def discover_ipc_entries(shm_dir="/dev/shm"):
    """Return all active IPC entries from valid, live registries."""
    root = Path(shm_dir)
    cleanup_stale_sessions(root)
    entries = {}
    for path in root.glob("godot_ipc_registry_*"):
        try:
            with path.open("rb") as registry_file:
                fcntl.flock(registry_file, fcntl.LOCK_SH)
                try:
                    prefix = registry_file.read(REGISTRY_HEADER.size)
                    if len(prefix) != REGISTRY_HEADER.size:
                        continue
                    (
                        magic,
                        abi_version,
                        header_size,
                        process_id,
                        session_id_raw,
                        _generation,
                        entry_count,
                        _reserved,
                    ) = REGISTRY_HEADER.unpack(prefix)
                    if (
                        magic != b"GDIPCREG"
                        or abi_version != ABI_VERSION
                        or header_size != registry_file.seek(0, os.SEEK_END)
                        or entry_count > 128
                    ):
                        continue
                    try:
                        os.kill(process_id, 0)
                    except ProcessLookupError:
                        continue
                    except PermissionError:
                        pass
                    if process_session_id(process_id) != _decode(session_id_raw):
                        continue

                    session_id = _decode(session_id_raw)
                    registry_file.seek(REGISTRY_HEADER.size)
                    for _ in range(entry_count):
                        entry = registry_file.read(IPC_DESCRIPTOR.size)
                        if len(entry) != IPC_DESCRIPTOR.size:
                            break
                        (
                            ipc_id_raw,
                            stream_type_raw,
                            shm_name_raw,
                            topic_name_raw,
                            frame_id_raw,
                            state,
                            active_users,
                        ) = IPC_DESCRIPTOR.unpack(entry)
                        if state != IPC_ACTIVE or active_users == 0:
                            continue
                        ipc_id = _decode(ipc_id_raw)
                        entries[(session_id, ipc_id)] = {
                            "ipc_id": ipc_id,
                            "stream_type": _decode(stream_type_raw),
                            "active_users": active_users,
                            "shm_name": _decode(shm_name_raw),
                            "topic_name": _decode(topic_name_raw),
                            "frame_id": _decode(frame_id_raw),
                            "session_id": session_id,
                            "process_id": process_id,
                        }
                finally:
                    fcntl.flock(registry_file, fcntl.LOCK_UN)
        except (FileNotFoundError, PermissionError, OSError, UnicodeDecodeError, struct.error):
            continue
    return entries


class IpcStream:
    """Attach to one IPC segment and read complete seqlock frames."""

    def __init__(self, shm_name, shm_dir="/dev/shm"):
        self.shm_dir = Path(shm_dir)
        self.fd = None
        self.mapping = None
        self.inode = None
        self.set_name(shm_name)

    def set_name(self, shm_name):
        self.shm_name = shm_name
        self.path = self.shm_dir / shm_name.lstrip("/")
        if self.mapping is not None:
            self.close()

    def close(self):
        if self.mapping is not None:
            self.mapping.close()
            self.mapping = None
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
        self.inode = None

    def _connect_if_needed(self):
        try:
            path_stat = self.path.stat()
        except FileNotFoundError:
            self.close()
            return False
        if self.mapping is not None and self.inode == path_stat.st_ino:
            return True

        self.close()
        fd = os.open(self.path, os.O_RDONLY)
        try:
            size = os.fstat(fd).st_size
            if size < DATA_HEADER_SIZE:
                raise ValueError(f"IPC segment is too small: {size} bytes")
            mapping = mmap.mmap(fd, size, access=mmap.ACCESS_READ)
        except BaseException:
            os.close(fd)
            raise
        self.fd = fd
        self.mapping = mapping
        self.inode = os.fstat(fd).st_ino
        return True

    def read_frame(self):
        if not self._connect_if_needed():
            return None

        values = DATA_HEADER.unpack_from(self.mapping, 0)
        (
            magic,
            abi_version,
            header_size,
            sequence,
            timestamp_ns,
            payload_bytes,
            capacity_bytes,
            flags,
            data_type,
            width,
            height,
            image_format,
            point_count,
            max_points,
            _reserved,
        ) = values
        if magic != b"GDIPCDAT" or abi_version != ABI_VERSION:
            raise ValueError("IPC segment has an unsupported ABI")
        if header_size != DATA_HEADER_SIZE or capacity_bytes > len(self.mapping) - header_size:
            raise ValueError("IPC segment header or capacity is invalid")
        if sequence == 0 or sequence & 1:
            return None
        if payload_bytes > capacity_bytes:
            raise ValueError("IPC payload length exceeds its capacity")

        payload = self.mapping[header_size : header_size + payload_bytes]
        completed_sequence = struct.unpack_from("<Q", self.mapping, 16)[0]
        if sequence != completed_sequence or completed_sequence & 1:
            return None
        return {
            "sequence": sequence // 2,
            "timestamp_ns": timestamp_ns,
            "payload_bytes": payload_bytes,
            "flags": flags,
            "data_type": data_type,
            "width": width,
            "height": height,
            "format": image_format,
            "point_count": point_count,
            "max_points": max_points,
            "payload": payload,
        }
