import time
from types import SimpleNamespace

import pytest
import rclpy
from astro_sensor.script import diagnostics
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from diagnostic_updater import DiagnosticStatusWrapper
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


def check(stream):
    return stream.check(DiagnosticStatusWrapper())


def test_stream_spikes_and_staleness(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(diagnostics.time, "monotonic", lambda: now[0])
    stream = diagnostics.Stream(3.0, 50.0, stationary_spike_limit=1.5)
    assert check(stream).level == DiagnosticStatus.WARN
    imu = Imu()
    imu.linear_acceleration.z = 9.81
    now[0] = 0.1
    stream.receive(imu)
    assert check(stream).level == DiagnosticStatus.OK
    imu.linear_acceleration.z = 15.0
    stream.receive(imu)
    assert check(stream).message == "Stationary acceleration spikes"
    assert check(stream).level == DiagnosticStatus.OK
    now[0] = 4.0
    assert check(stream).level == DiagnosticStatus.ERROR


def test_gnss_no_fix_and_invalid_position(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(diagnostics.time, "monotonic", lambda: now[0])
    stream = diagnostics.Stream(5.0, 1.0)
    fix = NavSatFix()
    fix.status.status = NavSatStatus.STATUS_NO_FIX
    now[0] = 1.0
    stream.receive(fix)
    assert check(stream).message == "Receiving data; no fix"
    fix.status.status = NavSatStatus.STATUS_FIX
    fix.latitude = float("nan")
    stream.receive(fix)
    assert check(stream).message == "Invalid samples"
    fix.latitude = 40.0
    fix.longitude = -100.0
    fix.altitude = float("nan")  # altitude may be unknown for a valid 2D fix
    stream.receive(fix)
    assert check(stream).level == DiagnosticStatus.OK


def test_disk_warning_and_missing_path(monkeypatch):
    monitor = SimpleNamespace(disk_path="/host/root", disk_warn=80.0)
    monkeypatch.setattr(
        diagnostics.shutil,
        "disk_usage",
        lambda path: SimpleNamespace(total=100, used=90, free=10),
    )
    stat = diagnostics.Diagnostics.disk(monitor, DiagnosticStatusWrapper())
    assert stat.level == DiagnosticStatus.WARN
    assert {v.key: v.value for v in stat.values}["used_percent"] == "90.0"

    def missing(path):
        raise FileNotFoundError(path)

    monkeypatch.setattr(diagnostics.shutil, "disk_usage", missing)
    stat = diagnostics.Diagnostics.disk(monitor, DiagnosticStatusWrapper())
    assert stat.level == DiagnosticStatus.WARN
    assert "unavailable" in stat.message


def test_ros_topics_and_watchdog():
    rclpy.init(args=["--ros-args", "-r", "__ns:=/diagnostics_test"])
    executor = SingleThreadedExecutor()
    monitor = diagnostics.Diagnostics()
    peer = Node("test_peer")
    executor.add_node(monitor)
    executor.add_node(peer)
    received = {}
    reliable_received = {}
    peer.create_subscription(
        DiagnosticArray,
        "/diagnostics",
        lambda msg: received.update({status.name: status for status in msg.status}),
        qos_profile_sensor_data,
    )
    peer.create_subscription(
        DiagnosticArray,
        "/diagnostics",
        lambda msg: reliable_received.update(
            {status.name: status for status in msg.status}
        ),
        10,
    )
    imu_pub = peer.create_publisher(Imu, "iim42652_imu_raw", qos_profile_sensor_data)
    gps_pub = peer.create_publisher(
        NavSatFix, "ublox_gnss_raw", qos_profile_sensor_data
    )
    firmware_pub = peer.create_publisher(
        DiagnosticArray, "astro/firmware_diagnostics", qos_profile_sensor_data
    )
    firmware = DiagnosticArray()
    firmware.status = [
        DiagnosticStatus(
            name="diagnostics_test/iim42652/firmware",
            message="Publish failures observed",
            level=DiagnosticStatus.WARN,
        )
    ]
    imu = Imu()
    imu.linear_acceleration.z = 9.81
    gps = NavSatFix()
    gps.status.status = NavSatStatus.STATUS_NO_FIX
    try:
        deadline = time.monotonic() + 6.0
        prefix = "/diagnostics_test/astro_diagnostics: "
        while time.monotonic() < deadline:
            imu_pub.publish(imu)
            gps_pub.publish(gps)
            firmware_pub.publish(firmware)
            executor.spin_once(timeout_sec=0.05)
            imu_status = received.get(prefix + "streams/iim42652_imu_raw")
            gps_status = received.get(prefix + "streams/ublox_gnss_raw")
            if (
                imu_status
                and gps_status
                and imu_status.message == "Receiving data"
                and gps_status.message == "Receiving data; no fix"
                and "diagnostics_test/iim42652/firmware" in reliable_received
            ):
                break
        else:
            pytest.fail(f"Expected stream diagnostics not received: {received}")
        assert imu_status.hardware_id == "diagnostics_test/iim42652_imu"
        assert gps_status.level == DiagnosticStatus.WARN
        assert "diagnostics_test/iim42652/firmware" in monitor.expected_statuses
        watchdog = monitor.check_watchdog(
            "diagnostics_test/motors/left", DiagnosticStatusWrapper()
        )
        assert watchdog.message == "Waiting for diagnostic source"
        monitor.watchdog_started -= monitor.watchdog_timeout + 1
        watchdog = monitor.check_watchdog(
            "diagnostics_test/motors/left", DiagnosticStatusWrapper()
        )
        assert watchdog.level == DiagnosticStatus.ERROR
        msg = DiagnosticArray()
        msg.status = [DiagnosticStatus(name="diagnostics_test/motors/left")]
        monitor.receive_diagnostics(msg)
        watchdog = monitor.check_watchdog(
            "diagnostics_test/motors/left", DiagnosticStatusWrapper()
        )
        assert watchdog.level == DiagnosticStatus.OK
    finally:
        executor.shutdown()
        peer.destroy_node()
        monitor.destroy_node()
        rclpy.shutdown()
