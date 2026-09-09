"""Convert explicitly declared point timing to FAST-LIO's timed PointCloud2."""
import math
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

_TYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
_UNITS = {"s": 1.0, "ms": 1e-3, "us": 1e-6, "ns": 1e-9}
_OUTPUT = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"],
                    "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
                    "offsets": [0, 4, 8, 12, 16, 20], "itemsize": 24})


def normalize_cloud(message: PointCloud2, *, time_field="timestamp", time_unit="s",
                    time_reference="absolute", ring_field="ring", max_scan_duration=0.25) -> PointCloud2:
    if time_unit not in _UNITS or time_reference not in ("absolute", "relative"):
        raise ValueError("time unit/reference must be explicitly supported")
    if not math.isfinite(max_scan_duration) or max_scan_duration <= 0:
        raise ValueError("max_scan_duration must be positive")
    if (message.width <= 0 or message.height <= 0 or message.point_step <= 0
            or message.row_step < message.width * message.point_step
            or len(message.data) < message.row_step * message.height):
        raise ValueError("invalid pointcloud dimensions/payload")
    fields = {f.name: f for f in message.fields}
    required = ["x", "y", "z", time_field] + ([ring_field] if ring_field else [])
    if len(fields) != len(message.fields) or any(name not in fields for name in required):
        raise ValueError("missing/duplicate coordinate, ring or time fields")
    names, formats, offsets = [], [], []
    endian = ">" if message.is_bigendian else "<"
    for name in dict.fromkeys(required + (["intensity"] if "intensity" in fields else [])):
        field = fields[name]
        if field.count != 1 or field.datatype not in _TYPES:
            raise ValueError("point fields must have one supported numeric value")
        dtype = np.dtype(endian + _TYPES[field.datatype])
        if field.offset + dtype.itemsize > message.point_step:
            raise ValueError("point field extends beyond payload stride")
        names.append(name); formats.append(dtype); offsets.append(field.offset)
    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": message.point_step})
    points = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                        strides=(message.row_step, message.point_step)).reshape(-1)
    times = points[time_field].astype(np.float64) * _UNITS[time_unit]
    if time_reference == "absolute":
        times -= message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    if not np.isfinite(times).all() or (times < -1e-6).any() or (times > max_scan_duration).any():
        raise ValueError("point time is outside the declared scan duration/reference")
    rings = points[ring_field].astype(np.float64) if ring_field else np.zeros(len(points))
    if not np.isfinite(rings).all() or (rings < 0).any() or (rings > 65535).any() or (rings != np.floor(rings)).any():
        raise ValueError("ring values must be uint16-compatible")
    valid = np.isfinite(points["x"]) & np.isfinite(points["y"]) & np.isfinite(points["z"])
    for axis in ("x", "y", "z"):
        valid &= np.abs(points[axis].astype(np.float64)) <= np.finfo(np.float32).max
    if not valid.any():
        raise ValueError("pointcloud has no finite float32 coordinates")
    order = np.flatnonzero(valid)
    order = order[np.argsort(times[order], kind="stable")]
    output = np.zeros(len(order), dtype=_OUTPUT)
    for name in ("x", "y", "z", "intensity"):
        if name in fields:
            output[name] = points[name][order]
    output["ring"] = rings[order]
    output["time"] = np.maximum(times[order], 0.0)
    result = PointCloud2()
    result.header = message.header
    result.height, result.width = 1, len(output)
    result.point_step, result.row_step = 24, 24 * len(output)
    result.is_bigendian, result.is_dense = False, True
    result.fields = [PointField(name=n, offset=o, datatype=t, count=1)
                     for n,o,t in zip(_OUTPUT.names, [0,4,8,12,16,20], [7,7,7,7,4,7])]
    result.data = output.tobytes()
    return result
