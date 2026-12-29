from types import SimpleNamespace

import pytest
from astro_sensor.script.astro_sensor import SensorSynchronization
from builtin_interfaces.msg import Time
from sensor_msgs.msg import NavSatFix, NavSatStatus


@pytest.mark.parametrize(
    "status", [NavSatStatus.STATUS_FIX, NavSatStatus.STATUS_NO_FIX]
)
def test_gnss_preserves_fix_and_frame_when_restamping(status):
    received = []
    stamp = Time(sec=42, nanosec=123)
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: stamp)
        ),
        gnss_publisher=SimpleNamespace(publish=received.append),
    )
    fix = NavSatFix()
    fix.header.stamp = Time(sec=7)
    fix.header.frame_id = "robot1/gps"
    fix.status.status = status
    fix.status.service = NavSatStatus.SERVICE_GPS
    fix.latitude = 42.5
    fix.longitude = -83.2
    fix.altitude = 271.0
    fix.position_covariance = [float(i) for i in range(9)]
    fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_KNOWN

    SensorSynchronization.gnss_callback(node, fix)

    assert len(received) == 1
    result = received[0]
    assert result.header.stamp == stamp
    assert result.header.frame_id == fix.header.frame_id
    assert result.status == fix.status
    assert result.latitude == fix.latitude
    assert result.longitude == fix.longitude
    assert result.altitude == fix.altitude
    assert list(result.position_covariance) == list(fix.position_covariance)
    assert result.position_covariance_type == fix.position_covariance_type
    assert fix.header.stamp == Time(sec=7)
