import math
import shutil
import time
from collections import deque
from functools import partial

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from diagnostic_updater import Updater
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


class Stream:
    def __init__(self, timeout, expected_rate, stationary_spike_limit=-1.0):
        self.timeout = timeout
        self.expected_rate = expected_rate
        self.start = time.monotonic()
        self.last = None
        self.samples = deque()
        self.invalid = 0
        self.last_fix = None
        self.covariance_type = None
        self.acceleration_magnitude = None
        self.angular_speed = None
        self.stationary_spike_limit = stationary_spike_limit
        self.spikes = 0

    def receive(self, msg):
        self.last = time.monotonic()
        self.samples.append(self.last)
        if isinstance(msg, Imu):
            vectors = (msg.linear_acceleration, msg.angular_velocity)
            if not all(
                math.isfinite(v)
                for vector in vectors
                for v in (vector.x, vector.y, vector.z)
            ):
                self.invalid += 1
            else:
                a, g = vectors
                self.acceleration_magnitude = math.hypot(a.x, a.y, a.z)
                self.angular_speed = math.hypot(g.x, g.y, g.z)
                if (
                    self.stationary_spike_limit >= 0
                    and abs(self.acceleration_magnitude - 9.81)
                    > self.stationary_spike_limit
                ):
                    self.spikes += 1
        else:
            self.last_fix = msg.status.status
            self.covariance_type = msg.position_covariance_type
            if msg.status.status != NavSatStatus.STATUS_NO_FIX and (
                not math.isfinite(msg.latitude)
                or not -90 <= msg.latitude <= 90
                or not math.isfinite(msg.longitude)
                or not -180 <= msg.longitude <= 180
            ):
                self.invalid += 1

    def check(self, stat):
        now = time.monotonic()
        while self.samples and self.samples[0] < now - 5.0:
            self.samples.popleft()
        elapsed = min(now - self.start, 5.0)
        age = None if self.last is None else now - self.last
        rate = len(self.samples) / elapsed if elapsed > 0 else 0.0
        stat.add("rate_hz", f"{rate:.2f}" if elapsed > 0 else "unavailable")
        stat.add("expected_rate_hz", str(self.expected_rate))
        stat.add(
            "last_sample_age_s", f"{age:.2f}" if age is not None else "unavailable"
        )
        stat.add("invalid_samples_window", str(self.invalid))
        if self.last_fix is not None:
            stat.add("fix_status", str(self.last_fix))
            stat.add("position_covariance_type", str(self.covariance_type))
        if self.acceleration_magnitude is not None:
            stat.add(
                "acceleration_magnitude_m_s2", f"{self.acceleration_magnitude:.3f}"
            )
            stat.add("angular_speed_rad_s", f"{self.angular_speed:.3f}")
        if self.stationary_spike_limit >= 0:
            stat.add("stationary_spikes_window", str(self.spikes))
        if age is None and now - self.start < self.timeout:
            stat.summary(DiagnosticStatus.WARN, "Waiting for data")
        elif age is None or age > self.timeout:
            stat.summary(DiagnosticStatus.ERROR, "No recent data")
        elif self.invalid:
            stat.summary(DiagnosticStatus.WARN, "Invalid samples")
        elif self.spikes:
            stat.summary(DiagnosticStatus.WARN, "Stationary acceleration spikes")
        elif self.last_fix == NavSatStatus.STATUS_NO_FIX:
            stat.summary(DiagnosticStatus.WARN, "Receiving data; no fix")
        elif elapsed >= 5.0 and rate < self.expected_rate * 0.5:
            stat.summary(DiagnosticStatus.WARN, "Low receive rate")
        else:
            stat.summary(DiagnosticStatus.OK, "Receiving data")
        self.invalid = 0
        self.spikes = 0
        return stat


class Diagnostics(Node):
    def __init__(self):
        super().__init__("astro_diagnostics")
        self.robot_id = self.get_namespace().strip("/") or "robot"
        self.disk_path = self.declare_parameter("disk_path", "/").value
        self.temperature_path = self.declare_parameter(
            "temperature_path", "/sys/class/thermal/thermal_zone0/temp"
        ).value
        self.cpu_warn = self.declare_parameter("cpu_usage_warn_percent", -1.0).value
        self.temp_warn = self.declare_parameter("cpu_temperature_warn_c", -1.0).value
        self.memory_warn = self.declare_parameter("memory_warn_percent", -1.0).value
        self.disk_warn = self.declare_parameter("disk_warn_percent", -1.0).value
        for value in (self.cpu_warn, self.temp_warn, self.memory_warn, self.disk_warn):
            if not math.isfinite(value) or (value < 0 and value != -1):
                raise ValueError(
                    "Warning thresholds must be non-negative or -1 to disable"
                )
        self.cpu_previous = None
        self.declare_parameter("diagnostic_updater.use_fqn", True)
        self.updater = Updater(self)
        self.updater.setHardwareID(self.robot_id + "/raspberry_pi")
        self.updater.add("system/cpu", self.cpu)
        self.updater.add("system/memory", self.memory)
        self.updater.add("system/disk", self.disk)
        self.streams = []
        self.stream_subscriptions = []
        self.expected_statuses = {}
        self.watchdog_started = time.monotonic()
        self.watchdog_timeout = self.declare_parameter("watchdog_timeout_s", 10.0).value
        if not math.isfinite(self.watchdog_timeout) or self.watchdog_timeout <= 0:
            raise ValueError("watchdog_timeout_s must be positive")
        watch_firmware = self.declare_parameter("watch_firmware", True).value
        watch_motors = self.declare_parameter("watch_motors", True).value
        watch_streams = self.declare_parameter("watch_streams", True).value
        if watch_firmware:
            self.firmware_diagnostics_publisher = self.create_publisher(
                DiagnosticArray, "/diagnostics", 10
            )
            self.stream_subscriptions.append(
                self.create_subscription(
                    DiagnosticArray,
                    "astro/firmware_diagnostics",
                    self.firmware_diagnostics_publisher.publish,
                    qos_profile_sensor_data,
                )
            )
        for name, msg_type, rate, timeout, enabled in (
            ("iim42652_imu_raw", Imu, 50.0, 3.0, True),
            ("bno055_imu_raw", Imu, 5.0, 3.0, False),
            ("ublox_gnss_raw", NavSatFix, 1.0, 5.0, True),
            ("mtk3333_gnss_raw", NavSatFix, 1.0, 5.0, False),
        ):
            stream_enabled = self.declare_parameter(
                f"streams.{name}.enabled", enabled
            ).value
            if not stream_enabled or not watch_streams:
                continue
            rate = self.declare_parameter(
                f"streams.{name}.expected_rate_hz", rate
            ).value
            timeout = self.declare_parameter(f"streams.{name}.timeout_s", timeout).value
            if (
                not math.isfinite(rate)
                or rate <= 0
                or not math.isfinite(timeout)
                or timeout <= 0
            ):
                raise ValueError(f"Invalid rate or timeout for {name}")
            spike_limit = -1.0
            if name == "iim42652_imu_raw":
                spike_limit = self.declare_parameter(
                    "streams.iim42652_imu_raw.stationary_spike_limit_m_s2", -1.0
                ).value
                if not math.isfinite(spike_limit) or (
                    spike_limit < 0 and spike_limit != -1
                ):
                    raise ValueError(
                        "Stationary spike limit must be non-negative or -1"
                    )
            stream = Stream(timeout, rate, spike_limit)
            self.streams.append(stream)
            self.stream_subscriptions.append(
                self.create_subscription(
                    msg_type, name, stream.receive, qos_profile_sensor_data
                )
            )
            self.updater.add(
                f"streams/{name}", partial(self.check_stream, stream, name)
            )
            if watch_firmware:
                device = name.split("_")[0]
                self.expected_statuses[f"{self.robot_id}/{device}/firmware"] = None
        if watch_motors:
            for side in ("left", "right"):
                self.expected_statuses[f"{self.robot_id}/motors/{side}"] = None
        if self.expected_statuses:
            self.stream_subscriptions.append(
                self.create_subscription(
                    DiagnosticArray,
                    "/diagnostics",
                    self.receive_diagnostics,
                    qos_profile_sensor_data,
                )
            )
            for name in self.expected_statuses:
                self.updater.add(f"watchdog/{name}", partial(self.check_watchdog, name))

    def receive_diagnostics(self, msg):
        now = time.monotonic()
        for status in msg.status:
            if status.name in self.expected_statuses:
                self.expected_statuses[status.name] = now

    def check_watchdog(self, name, stat):
        last = self.expected_statuses[name]
        age = time.monotonic() - (last if last is not None else self.watchdog_started)
        stat.add("source_status", name)
        stat.add(
            "last_status_age_s", f"{age:.2f}" if last is not None else "unavailable"
        )
        if age > self.watchdog_timeout:
            stat.summary(DiagnosticStatus.ERROR, "Diagnostic source missing")
        elif last is None:
            stat.summary(DiagnosticStatus.WARN, "Waiting for diagnostic source")
        else:
            stat.summary(DiagnosticStatus.OK, "Diagnostic source active")
        return stat

    def check_stream(self, stream, name, stat):
        stat.hardware_id = self.robot_id + "/" + name.removesuffix("_raw")
        return stream.check(stat)

    def cpu(self, stat):
        try:
            with open("/proc/stat", encoding="ascii") as source:
                fields = source.readline().split()
            ticks = [int(value) for value in fields[1:]]
            if fields[0] != "cpu" or len(ticks) < 4:
                raise ValueError("Invalid /proc/stat CPU counters")
            total = sum(ticks[:8])
            idle = ticks[3] + (ticks[4] if len(ticks) > 4 else 0)
            usage = None
            if self.cpu_previous is not None:
                delta_total = total - self.cpu_previous[0]
                delta_idle = idle - self.cpu_previous[1]
                if delta_total <= 0 or delta_idle < 0 or delta_idle > delta_total:
                    raise ValueError("Invalid CPU counter delta")
                usage = 100 * (1 - delta_idle / delta_total)
                stat.add("usage_percent", f"{usage:.1f}")
            else:
                stat.add("usage_percent", "unavailable")
            self.cpu_previous = (total, idle)
            with open(self.temperature_path, encoding="ascii") as source:
                temperature = int(source.read().strip()) / 1000.0
            stat.add("temperature_c", f"{temperature:.1f}")
            if (
                self.cpu_warn >= 0 and usage is not None and usage >= self.cpu_warn
            ) or (self.temp_warn >= 0 and temperature >= self.temp_warn):
                stat.summary(DiagnosticStatus.WARN, "CPU warning threshold exceeded")
            else:
                stat.summary(DiagnosticStatus.OK, "CPU measurements available")
        except (OSError, ValueError, IndexError) as exc:
            stat.summary(DiagnosticStatus.WARN, f"CPU measurement unavailable: {exc}")
        return stat

    def memory(self, stat):
        try:
            with open("/proc/meminfo", encoding="ascii") as source:
                entries = {
                    line.split(":")[0]: line.split()[1]
                    for line in source
                    if ":" in line
                }
            total = int(entries["MemTotal"])
            available = int(entries["MemAvailable"])
            if total <= 0:
                raise ValueError("Invalid total memory")
            used = 100 * (total - available) / total
            stat.add("used_percent", f"{used:.1f}")
            stat.add("available_mib", f"{available / 1024:.1f}")
            stat.add("swap_total_mib", f"{int(entries['SwapTotal']) / 1024:.1f}")
            stat.add("swap_free_mib", f"{int(entries['SwapFree']) / 1024:.1f}")
            stat.summary(
                DiagnosticStatus.WARN
                if self.memory_warn >= 0 and used >= self.memory_warn
                else DiagnosticStatus.OK,
                "Memory warning threshold exceeded"
                if self.memory_warn >= 0 and used >= self.memory_warn
                else "Memory measurements available",
            )
        except (OSError, ValueError, KeyError, IndexError) as exc:
            stat.summary(
                DiagnosticStatus.WARN, f"Memory measurement unavailable: {exc}"
            )
        return stat

    def disk(self, stat):
        try:
            usage = shutil.disk_usage(self.disk_path)
            stat.add("mount", self.disk_path)
            used = 100 * usage.used / usage.total
            stat.add("used_percent", f"{used:.1f}")
            stat.add("available_gib", f"{usage.free / 1024**3:.2f}")
            stat.summary(
                DiagnosticStatus.WARN
                if self.disk_warn >= 0 and used >= self.disk_warn
                else DiagnosticStatus.OK,
                "Disk warning threshold exceeded"
                if self.disk_warn >= 0 and used >= self.disk_warn
                else "Disk measurements available",
            )
        except (OSError, ZeroDivisionError) as exc:
            stat.summary(DiagnosticStatus.WARN, f"Disk measurement unavailable: {exc}")
        return stat


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Diagnostics()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
