import struct
import pytest
from sensor_msgs.msg import PointCloud2, PointField
from sensor_bridge.normalize import normalize_cloud


def cloud(endian="<"):
    msg = PointCloud2()
    msg.header.frame_id = "sensor"
    msg.header.stamp.sec = 1_700_000_000
    msg.height, msg.width, msg.point_step, msg.row_step = 1, 2, 26, 56
    msg.is_bigendian = endian == ">"
    names = ["x", "y", "z", "intensity", "ring", "timestamp"]
    offsets = [0, 4, 8, 12, 16, 18]
    types = [7, 7, 7, 7, 4, 8]
    msg.fields = [PointField(name=n, offset=o, datatype=t, count=1) for n,o,t in zip(names,offsets,types)]
    msg.data = struct.pack(endian+"ffffHd",1.,2.,3.,4.,191,1_700_000_000.1) + struct.pack(endian+"ffffHd",5.,6.,7.,8.,0,1_700_000_000.01) + bytes(4)
    return msg


@pytest.mark.parametrize("endian", ["<", ">"])
def test_absolute_seconds_preserve_rings_and_sort_relative_point_time(endian):
    result = normalize_cloud(cloud(endian), time_field="timestamp", time_unit="s", time_reference="absolute")
    assert result.width == 2 and result.height == 1
    assert result.header.frame_id == "sensor"
    first = struct.unpack_from("<ffffHxxf",result.data,0)
    last = struct.unpack_from("<ffffHxxf",result.data,24)
    assert first[0] == 5. and first[4] == 0
    assert abs(first[5] - .01) < 1e-6
    assert last[4] == 191 and abs(last[5] - .1) < 1e-6


def test_missing_or_wrong_time_contract_is_rejected():
    with pytest.raises(ValueError, match="time"):
        normalize_cloud(cloud(), time_field="time")
    with pytest.raises(ValueError, match="duration|time"):
        normalize_cloud(cloud(), time_field="timestamp", time_reference="relative")


def test_truncated_payload_is_rejected():
    message = cloud(); message.data = message.data[:-10]
    with pytest.raises(ValueError, match="payload"):
        normalize_cloud(message, time_field="timestamp", time_reference="absolute")


def test_float64_coordinates_that_overflow_float32_are_rejected():
    message = PointCloud2()
    message.width = message.height = 1
    message.point_step = message.row_step = 28
    message.fields = [PointField(name=n, offset=o, datatype=t, count=1)
                      for n,o,t in [("x",0,8),("y",8,8),("z",16,8),("time",24,7)]]
    message.data = struct.pack("<dddf",1e100,1.0,2.0,0.01)
    with pytest.raises(ValueError, match="finite|float32"):
        normalize_cloud(message,time_field="time",time_reference="relative",ring_field="")
