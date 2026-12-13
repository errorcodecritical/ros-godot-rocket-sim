"""Decoding helpers for sensor messages, shared by the dashboard and the recorder."""

import numpy as np
from sensor_msgs.msg import PointField

POINTFIELD_DTYPES = {
    PointField.INT8: "i1", PointField.UINT8: "u1",
    PointField.INT16: "i2", PointField.UINT16: "u2",
    PointField.INT32: "i4", PointField.UINT32: "u4",
    PointField.FLOAT32: "f4", PointField.FLOAT64: "f8",
}

IMAGE_CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def image_to_array(msg):
    """Return the image as uint8 (rows, cols) or (rows, cols, RGB[A]), or None."""
    channels = IMAGE_CHANNELS.get(msg.encoding)
    if channels is None or msg.width == 0 or msg.height == 0:
        return None
    data = np.frombuffer(msg.data, dtype=np.uint8)
    row_bytes = msg.width * channels
    if msg.step < row_bytes or data.size < msg.step * msg.height:
        return None
    rows = data[: msg.step * msg.height].reshape(msg.height, msg.step)[:, :row_bytes]
    if channels == 1:
        return rows.reshape(msg.height, msg.width)
    image = rows.reshape(msg.height, msg.width, channels)
    if msg.encoding.startswith("bgr"):
        image = image[..., [2, 1, 0] + ([3] if channels == 4 else [])]
    return image


def cloud_to_xyz(msg, max_points=None):
    """Return finite points as float32 (N, 3), or None if x/y/z are missing."""
    fields = {f.name: f for f in msg.fields}
    if not all(name in fields for name in ("x", "y", "z")) or msg.point_step == 0:
        return None
    count = msg.width * msg.height
    if count == 0:
        return np.empty((0, 3), np.float32)
    endian = ">" if msg.is_bigendian else "<"
    formats, offsets = [], []
    for name in ("x", "y", "z"):
        code = POINTFIELD_DTYPES.get(fields[name].datatype)
        if code is None:
            return None
        formats.append(endian + code)
        offsets.append(fields[name].offset)
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": formats,
                      "offsets": offsets, "itemsize": msg.point_step})
    points = np.frombuffer(bytes(msg.data[: count * msg.point_step]), dtype=dtype, count=count)
    xyz = np.column_stack([points["x"], points["y"], points["z"]]).astype(np.float32)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if max_points is not None and len(xyz) > max_points:
        xyz = xyz[np.random.default_rng(0).choice(len(xyz), max_points, replace=False)]
    return xyz
