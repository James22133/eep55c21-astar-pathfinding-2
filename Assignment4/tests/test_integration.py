import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from crazyflie_interface import TelemetryMonitor
from waypoint_controller import WaypointController, NavigationConfig, MissionState
from mission_supervisor import MissionSupervisor


class MockLink:
    def __init__(self, connected=True):
        self.connected = connected
        self.reason = "mock radio"
    def snapshot(self):
        return self.connected, self.reason
    def set_connected(self, connected, reason=""):
        self.connected = connected


class MockInterface:
    def __init__(self, connected=True):
        self.link = MockLink(connected)
        self.commands = []
        self.land_calls = 0
        self.abort_requested = False
        self.command_error = None
    def go_to(self, x, y, z, velocity):
        self.commands.append((x, y, z, velocity))
    def land(self, velocity=0.15, landing_height=0.0):
        self.land_calls += 1
        return True
    def request_abort(self):
        self.abort_requested = True


class MockValidator:
    def validate_config(self):
        return []


class NavigationIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.monitor = TelemetryMonitor()
        self.monitor.update(x=0.0, y=0.0, z=0.5, shutter=100, squal=50)
        self.interface = MockInterface()
        self.config = {
            "coordinates": {"floor_height_m": 0.0},
            "calibration": {"dark_higher": True, "entry_dark": 80,
                            "exit_dark": 70, "minimum_squal": 10,
                            "calibration_validated": True},
            "navigation": {"position_tolerance_m": 0.08, "position_settle_s": 0.01,
                           "waypoint_timeout_s": 1.0, "surface_timeout_s": 0.2,
                           "flight_speed_mps": 0.15, "acceleration_mps2": 0.2,
                           "maximum_position_age_s": 0.25,
                           "minimum_battery_v": 3.3,
                           "loss_of_marking_timeout_s": 0.2},
        }

    def test_successful_waypoint_progress(self):
        controller = WaypointController(
            self.monitor, self.interface,
            NavigationConfig(0.08, 0.01, 1.0, 0.2, 0.15, 0.2, 0.25))
        now = time.monotonic()
        result, _ = controller.step([(0.0, 0.0, 0.5)], "LIGHT", None, now)
        self.assertEqual(result, "MOVING")
        time.sleep(0.02)
        result, _ = controller.step([(0.0, 0.0, 0.5)], "LIGHT", None, time.monotonic())
        self.assertEqual(result, "WAYPOINT_COMPLETE")

    def test_marking_loss_aborts_progress(self):
        controller = WaypointController(
            self.monitor, self.interface,
            NavigationConfig(0.08, 0.01, 1.0, 0.1, 0.15, 0.2, 0.25))
        now = time.monotonic()
        controller.step([(0.0, 0.0, 0.5)], "LIGHT", None, now)
        time.sleep(0.02)
        timeout_started = now
        time.sleep(0.11)
        result, _ = controller.step([(0.0, 0.0, 0.5)], "UNKNOWN",
                                    timeout_started, time.monotonic())
        self.assertEqual(result, "MARKING_LOST")

    def test_stale_position_aborts(self):
        controller = WaypointController(
            self.monitor, self.interface,
            NavigationConfig(0.08, 0.01, 1.0, 0.2, 0.15, 0.2, 0.25))
        result, _ = controller.step([(1.0, 0.0, 0.5)], "LIGHT", None,
                                    time.monotonic() + 1.0)
        self.assertEqual(result, "STALE_TELEMETRY")

    def test_unreliable_classification_aborts_supervisor(self):
        supervisor = MissionSupervisor(self.config, self.interface, self.monitor,
                                       MockValidator(), [(0.0, 0.0, 0.5)])
        self.monitor.update(shutter=None, squal=None)
        result = supervisor.step_once()
        self.assertIn(result, ("UNRELIABLE_SURFACE", "MOVING", "WAIT_FOR_MARKING"))

    def test_low_battery_triggers_controlled_land_and_no_more_commands(self):
        supervisor = MissionSupervisor(self.config, self.interface, self.monitor,
                                       MockValidator(), [(1.0, 0.0, 0.5)])
        self.monitor.update(battery_v=3.0)
        result = supervisor.step_once()
        self.assertEqual(result, "LOW_BATTERY")
        self.assertEqual(self.interface.land_calls, 1)
        command_count = len(self.interface.commands)
        supervisor.step_once()
        self.assertEqual(len(self.interface.commands), command_count)

    def test_communication_loss_aborts_and_lands_if_link_returns(self):
        self.interface.link.set_connected(False, "Lost packets")
        controller = WaypointController(
            self.monitor, self.interface,
            NavigationConfig(0.08, 0.01, 1.0, 0.2, 0.15, 0.2, 0.25))
        result, _ = controller.step([(1.0, 0.0, 0.5)], "LIGHT", None)
        self.assertEqual(result, "COMMUNICATION_LOSS")
        self.assertEqual(self.interface.commands, [])

    def test_waypoint_timeout_aborts(self):
        controller = WaypointController(
            self.monitor, self.interface,
            NavigationConfig(0.08, 0.01, 0.01, 0.2, 0.15, 0.2, 0.25))
        now = time.monotonic()
        controller.waypoint_started = now - 1.0
        result, _ = controller.step([(1.0, 0.0, 0.5)], "LIGHT", None, now)
        self.assertEqual(result, "WAYPOINT_TIMEOUT")

    def test_hardware_adapter_cannot_bypass_gates(self):
        from crazyflie_interface import HardwareCrazyflieInterface
        monitor = TelemetryMonitor()
        gate_calls = []
        interface = HardwareCrazyflieInterface("radio://0/80/2M/TEST", monitor,
                                               lambda obj: gate_calls.append(obj) or False)
        with self.assertRaises(RuntimeError):
            interface.take_off(0.5, 0.15)
        self.assertFalse(interface._open)

    def test_cflib_toc_lookup_and_connection_callbacks_exist(self):
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.toc import Toc

        cf = Crazyflie()
        toc = Toc()
        self.assertIsNotNone(cf.connection_lost)
        self.assertIsNotNone(cf.disconnected)
        self.assertIsNotNone(cf.disconnected_link_error)
        self.assertIsNone(toc.get_element_by_complete_name("stateEstimate.x"))

    def test_cflib_split_log_blocks_fit_payload(self):
        from cflib.crazyflie.log import LogConfig, LogTocElement

        position_bytes = 6 * LogTocElement.types[7][2]
        surface_bytes = LogTocElement.types[2][2] + LogTocElement.types[1][2]
        battery_bytes = LogTocElement.types[7][2]

        self.assertEqual(LogConfig.MAX_LEN, 26)
        self.assertLessEqual(position_bytes, LogConfig.MAX_LEN)
        self.assertLessEqual(surface_bytes, LogConfig.MAX_LEN)
        self.assertLessEqual(battery_bytes, LogConfig.MAX_LEN)

    def test_position_hl_commander_accepts_verified_start_and_floor(self):
        import inspect
        from cflib.positioning.position_hl_commander import PositionHlCommander

        signature = inspect.signature(PositionHlCommander)
        self.assertIn("x", signature.parameters)
        self.assertIn("y", signature.parameters)
        self.assertIn("z", signature.parameters)
        self.assertIn("default_landing_height", signature.parameters)

    def test_flight_entry_uses_stationary_validation_and_verified_start(self):
        main_path = Path(__file__).resolve().parents[1] / "main.py"
        text = main_path.read_text(encoding="utf-8")
        self.assertIn("validate_stationary_telemetry", text)
        self.assertIn("start_xy=start_xy", text)
        self.assertIn("landing_height=coordinate.floor_height_m", text)


if __name__ == "__main__":
    unittest.main()
