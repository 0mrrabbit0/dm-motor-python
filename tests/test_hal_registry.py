import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from dm_gripper import Gripper, HardwareConfig, MechanismType
from dm_gripper.hal.interfaces.gripper_actuator import GripperActuatorPort
from dm_gripper.hal.interfaces.tactile_sensor import TactileSensorPort
from dm_gripper.hal.motor.damiao.controller import GripperController
from dm_gripper.hal.registry import (
    MotorDriverRequest,
    MotorSession,
    TactileDriverRequest,
    motor_driver_factory,
    register_motor_driver,
    register_tactile_driver,
    tactile_driver_factory,
)
from dm_gripper.hal.tactile.xense.sensor import XenseSensor
from dm_gripper.runtime.composition import open_motor_session


class _FakeActuator:
    default_move_duration_s = 2.0
    is_enabled = True

    def __init__(self):
        self.calls = []

    def disable(self):
        self.calls.append(("disable",))

    def force_limited_move_to_pct(self, percent, effort_limit, duration=None):
        self.calls.append(("force_limited", percent, effort_limit, duration))

    def move_to_pct(self, percent, duration=None):
        self.calls.append(("move", percent, duration))

    def set_grip_torque(self, torque_nm):
        self.calls.append(("torque", torque_nm))


class HardwareConfigTests(unittest.TestCase):
    def test_driver_names_are_normalized_and_options_are_copied(self):
        options = {"nom_baud_hz": 500_000}

        config = HardwareConfig(
            motor_driver=" DaMiao ",
            tactile_driver=" XENSE ",
            motor_options=options,
        )
        options["nom_baud_hz"] = 1

        self.assertEqual(config.motor_driver, "damiao")
        self.assertEqual(config.tactile_driver, "xense")
        self.assertIsNone(config.mechanism)
        self.assertEqual(config.motor_options["nom_baud_hz"], 500_000)

    def test_empty_driver_name_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "motor_driver"):
            HardwareConfig(motor_driver=" ")


class HalRegistryTests(unittest.TestCase):
    def test_builtin_drivers_implement_the_vendor_neutral_interfaces(self):
        controller = GripperController(SimpleNamespace(), 1, 17)
        sensor = XenseSensor("SENSOR-1", sensor_class=SimpleNamespace())

        self.assertIsInstance(controller, GripperActuatorPort)
        self.assertIsInstance(sensor, TactileSensorPort)

    def test_custom_factories_are_selected_by_driver_name(self):
        captured = []
        closed = []
        actuator = _FakeActuator()

        def motor_factory(request):
            captured.append(request)
            return MotorSession(actuator, lambda: closed.append(True))

        def tactile_factory(request):
            captured.append(request)
            return SimpleNamespace(sensor_id="L"), SimpleNamespace(sensor_id="R")

        register_motor_driver("test-motor", motor_factory)
        register_tactile_driver("test-tactile", tactile_factory)

        motor_request = MotorDriverRequest(
            can_id=1,
            master_id=17,
            adapter_serial=None,
            calibration_path="calibration.json",
            mechanism=MechanismType.RACK_AND_PINION,
            friction_path=None,
            auto_enable=True,
        )
        tactile_request = TactileDriverRequest(
            left_id="L",
            right_id="R",
            outputs=(),
        )
        session = motor_driver_factory("TEST-MOTOR")(motor_request)
        pair = tactile_driver_factory("test-tactile")(tactile_request)
        session.close()
        session.close()

        self.assertIs(session.actuator, actuator)
        self.assertEqual([sensor.sensor_id for sensor in pair], ["L", "R"])
        self.assertEqual(captured, [motor_request, tactile_request])
        self.assertEqual(closed, [True])

    def test_unknown_driver_reports_registered_choices(self):
        with self.assertRaisesRegex(ValueError, "registered drivers: damiao"):
            motor_driver_factory("missing")
        with self.assertRaisesRegex(ValueError, "xense"):
            tactile_driver_factory("missing")

    def test_motor_session_infers_mechanism_from_device_calibration(self):
        actuator = _FakeActuator()
        captured = []

        def factory(request):
            captured.append(request)
            return MotorSession(actuator, lambda: None)

        register_motor_driver("mechanism-inference-test", factory)
        with tempfile.TemporaryDirectory() as directory:
            calibration = Path(directory) / "gripper_calibration.json"
            calibration.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "mechanism": "lead_screw",
                        "angle_close": 0.0,
                        "angle_open": 4.0,
                        "stroke_mm": 40.0,
                    }
                ),
                encoding="utf-8",
            )
            session = open_motor_session(
                driver="mechanism-inference-test",
                can_id=1,
                master_id=17,
                adapter_serial=None,
                calibration_path=str(calibration),
                mechanism=None,
                friction_path=None,
                auto_enable=False,
            )
            session.close()

            self.assertIs(captured[0].mechanism, MechanismType.LEAD_SCREW)

            with self.assertRaisesRegex(ValueError, "hardware mechanism"):
                open_motor_session(
                    driver="mechanism-inference-test",
                    can_id=1,
                    master_id=17,
                    adapter_serial=None,
                    calibration_path=str(calibration),
                    mechanism=MechanismType.RACK_AND_PINION,
                    friction_path=None,
                    auto_enable=False,
                )


class GripperHardwareSelectionTests(unittest.TestCase):
    def test_public_api_routes_motor_and_tactile_through_hardware_config(self):
        actuator = _FakeActuator()
        session = MotorSession(actuator, lambda: None)
        hardware = HardwareConfig(
            motor_driver="custom-motor",
            tactile_driver="custom-touch",
            mechanism=MechanismType.LEAD_SCREW,
            motor_options={"bus": "A"},
            tactile_options={"mode": "force"},
        )
        tactile_service = SimpleNamespace(close=lambda: None)

        with (
            patch(
                "dm_gripper.api.client._resolve_calibration_path",
                return_value="/tmp/calibration.json",
            ),
            patch(
                "dm_gripper.api.client.open_motor_session",
                return_value=session,
            ) as open_motor,
            patch(
                "dm_gripper.api.client.open_tactile_service",
                return_value=tactile_service,
            ) as open_tactile,
        ):
            gripper = Gripper(hardware=hardware, auto_enable=False)
            gripper.set_position(25.0, speed=0.5)
            gripper.set_position(10.0, force_limit=0.2)
            gripper.set_torque(0.3)
            gripper.connect_tactile("LEFT", "RIGHT", config_path="touch.json")

        self.assertEqual(
            actuator.calls,
            [
                ("move", 25.0, 4.0),
                ("force_limited", 10.0, 0.2, None),
                ("torque", 0.3),
            ],
        )
        self.assertEqual(open_motor.call_args.kwargs["driver"], "custom-motor")
        self.assertIs(
            open_motor.call_args.kwargs["mechanism"], MechanismType.LEAD_SCREW
        )
        self.assertEqual(open_motor.call_args.kwargs["driver_options"], {"bus": "A"})
        self.assertEqual(open_tactile.call_args.kwargs["driver"], "custom-touch")
        self.assertEqual(
            open_tactile.call_args.kwargs["driver_options"],
            {"mode": "force"},
        )


if __name__ == "__main__":
    unittest.main()
