"""cflib hardware adapter and safe telemetry monitoring."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable


@dataclass
class Telemetry:
    timestamp: float
    position_timestamp: float | None = None
    surface_timestamp: float | None = None
    battery_timestamp: float | None = None
    x: float | None = None
    y: float | None = None
    z: float | None = None
    vx: float | None = None
    vy: float | None = None
    vz: float | None = None
    battery_v: float | None = None
    shutter: int | None = None
    squal: int | None = None


class TelemetryMonitor:
    def __init__(self):
        self.latest = Telemetry(timestamp=time.monotonic())
        self._lock = threading.Lock()

    def update(self, **values):
        now = time.monotonic()
        with self._lock:
            for key, value in values.items():
                setattr(self.latest, key, value)
            self.latest.timestamp = now
            if all(key in values for key in ("x", "y", "z")):
                self.latest.position_timestamp = now
            if "shutter" in values and "squal" in values:
                self.latest.surface_timestamp = now
            if "battery_v" in values:
                self.latest.battery_timestamp = now

    def snapshot(self) -> Telemetry:
        with self._lock:
            return Telemetry(**vars(self.latest).copy())

    def position_age(self, now: float | None = None) -> float:
        telemetry = self.snapshot()
        if telemetry.position_timestamp is None:
            return float("inf")
        return (now or time.monotonic()) - telemetry.position_timestamp

    def surface_age(self, now: float | None = None) -> float:
        telemetry = self.snapshot()
        if telemetry.surface_timestamp is None:
            return float("inf")
        return (now or time.monotonic()) - telemetry.surface_timestamp


class LinkState:
    def __init__(self):
        self.connected = False
        self.last_error = "Not connected"
        self._lock = threading.Lock()

    def set_connected(self, connected: bool, error: str = ""):
        with self._lock:
            self.connected = connected
            if error:
                self.last_error = error

    def snapshot(self) -> tuple[bool, str]:
        with self._lock:
            return self.connected, self.last_error


class HardwareCrazyflieInterface:
    """Real cflib adapter. Requires explicit externally validated gates."""

    def __init__(self, uri: str, monitor: TelemetryMonitor, gates: Callable[[object], bool]):
        if not uri or "SET_" in uri:
            raise ValueError("Assigned radio URI is not configured")
        self.uri = uri
        self.monitor = monitor
        self.gates = gates
        self.link = LinkState()
        self.scf = None
        self.cf = None
        self.commander = None
        self._open = False
        self._abort_requested = threading.Event()
        self._command_thread = None
        self.command_error = None

    def connect(self, timeout_s: float = 10.0):
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

        cflib.crtp.init_drivers()
        self.cf = Crazyflie(rw_cache="./data/cache")
        self.cf.connected.add_callback(lambda _: self.link.set_connected(True, "Connected"))
        self.cf.connection_lost.add_callback(self._connection_lost)
        self.cf.disconnected.add_callback(self._disconnected)
        self.cf.disconnected_link_error.add_callback(self._link_error)

        self.scf = SyncCrazyflie(self.uri, cf=self.cf)
        worker = threading.Thread(target=self.scf.open_link, daemon=True)
        worker.start()
        worker.join(timeout_s)
        if worker.is_alive():
            raise RuntimeError("Radio connection timed out")
        if not self.cf.is_connected():
            raise RuntimeError("Radio connection failed")
        self.scf.wait_for_params()
        self._open = True
        self._start_logging()

    def _disconnected(self, uri):
        self.link.set_connected(False, "Radio link disconnected")

    def _link_error(self, uri, message):
        self.link.set_connected(False, f"Radio link error: {message}")

    def _connection_lost(self, uri, message):
        self.link.set_connected(False, f"Radio connection lost: {message}")

    def _start_logging(self):
        from cflib.crazyflie.log import LogConfig

        blocks = (
            ("A4Position", (
                ("stateEstimate.x", "float"), ("stateEstimate.y", "float"),
                ("stateEstimate.z", "float"), ("stateEstimate.vx", "float"),
                ("stateEstimate.vy", "float"), ("stateEstimate.vz", "float"))),
            ("A4Surface", (
                ("motion.shutter", "uint16_t"), ("motion.squal", "uint8_t"))),
            ("A4Battery", (("pm.vbat", "float"),)),
        )
        self._loggers = []

        for block_name, variables in blocks:
            config = LogConfig(name=block_name, period_in_ms=100)
            for name, dtype in variables:
                if not self._logging_variable_available(name):
                    raise RuntimeError(f"Required logging variable unavailable: {name}")
                config.add_variable(name, dtype)

            def callback(timestamp, data, logconfig, names=block_name):
                values = {}
                if names == "A4Position":
                    if all(name in data for name in (
                            "stateEstimate.x", "stateEstimate.y", "stateEstimate.z")):
                        values.update(x=float(data["stateEstimate.x"]),
                                      y=float(data["stateEstimate.y"]),
                                      z=float(data["stateEstimate.z"]))
                        if all(name in data for name in (
                                "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz")):
                            values.update(vx=float(data["stateEstimate.vx"]),
                                          vy=float(data["stateEstimate.vy"]),
                                          vz=float(data["stateEstimate.vz"]))
                elif names == "A4Surface":
                    if "motion.shutter" in data and "motion.squal" in data:
                        values.update(shutter=int(data["motion.shutter"]),
                                      squal=int(data["motion.squal"]))
                elif names == "A4Battery" and "pm.vbat" in data:
                    values["battery_v"] = float(data["pm.vbat"])
                self.monitor.update(**values)

            config.data_received_cb.add_callback(callback)
            self.cf.log.add_config(config)
            config.start()
            self._loggers.append(config)

    def _logging_variable_available(self, name: str) -> bool:
        try:
            return self.cf.log.toc.get_element_by_complete_name(name) is not None
        except Exception:
            return False

    def deck_status(self) -> dict:
        parameter_names = ("deck.bcFlow2", "deck.bcLoco")
        values = {}
        for name in parameter_names:
            try:
                element = self.cf.param.toc.get_element_by_complete_name(name)
                values[name] = None if element is None else self.cf.param.get_value(name)
            except Exception:
                values[name] = None
        flow = values["deck.bcFlow2"] == 1
        loco = values["deck.bcLoco"] == 1
        return {"flow_detected": flow, "loco_detected": loco,
                "parameters": values}

    def request_abort(self):
        self._abort_requested.set()

    def take_off(self, height: float, velocity: float,
                  start_xy: tuple[float, float] | None = None,
                  landing_height: float = 0.0):
        if not self.gates(self):
            raise RuntimeError("Pre-flight gates rejected take-off")
        if start_xy is None:
            raise RuntimeError("Verified starting position is required")
        if height <= landing_height:
            raise RuntimeError("Flight altitude must be above the landing-height reference")

        from cflib.positioning.position_hl_commander import PositionHlCommander
        self.commander = PositionHlCommander(
            self.scf, x=start_xy[0], y=start_xy[1], z=landing_height,
            default_height=height, default_velocity=velocity,
            default_landing_height=landing_height,
            controller=PositionHlCommander.CONTROLLER_PID)
        self.commander.take_off(height, velocity)

    def go_to(self, x: float, y: float, z: float, velocity: float):
        if not self._open or not self.cf.is_connected():
            raise RuntimeError("Cannot send waypoint command: radio link unavailable")
        if not self.gates(self):
            raise RuntimeError("Pre-flight gates rejected waypoint command")
        if self._abort_requested.is_set():
            raise RuntimeError("Abort requested; waypoint command suppressed")
        if self.commander is None:
            raise RuntimeError("Take-off has not been completed")
        if self._command_thread is not None and self._command_thread.is_alive():
            return

        def send_command():
            try:
                self.commander.go_to(x, y, z, velocity)
            except Exception as exc:
                self.command_error = str(exc)

        self.command_error = None
        self._command_thread = threading.Thread(target=send_command, daemon=True)
        self._command_thread.start()

    def land(self, velocity: float = 0.15, landing_height: float = 0.0):
        if self.commander is not None:
            try:
                self.commander.land(velocity, landing_height)
                return True
            except Exception:
                return False
        return False

    def emergency_stop_if_supported(self):
        """Never invoked unless explicitly approved in staff procedure."""
        raise RuntimeError("Motor cutoff is unavailable and not an approved routine landing method")

    def close(self):
        if self._open:
            try:
                if self.commander is not None:
                    landing_height = getattr(self.commander, "_default_landing_height", 0.0)
                    self.land(landing_height=landing_height)
            finally:
                try:
                    for logger in self._loggers:
                        logger.stop()
                except Exception:
                    pass
                self.scf.close_link()
                self._open = False


# Backwards-compatible offline name used by existing simulations.
class CrazyflieInterface:
    def __init__(self, uri: str):
        self.uri = uri
        self.connected = False

    def connect(self):
        raise RuntimeError("Offline interface cannot connect or arm a drone")

    def go_to(self, x: float, y: float, z: float, velocity: float):
        raise RuntimeError("Offline interface: physical navigation disabled")

    def land(self):
        return False
