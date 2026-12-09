"""Parameter input/default/launch boundary regressions. No windows, devices or network."""
import importlib.util
import os
from pathlib import Path
import shlex
import subprocess
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from teleop_v2.launch_parameters import ParameterError, parameter_arguments, resolve_parameters
from teleop_v2.parameter_form import LaunchSelection, launch_plan, start_selection

ROOT = Path(__file__).resolve().parents[1]


class TestLaunchParameters(unittest.TestCase):
    def test_blank_and_whitespace_use_site_defaults_not_cli_offline_defaults(self):
        values = resolve_parameters({"duration_s":" ","gripper_speed":"","gripper_force":None})
        self.assertEqual(values["duration_s"],30)
        self.assertEqual(values["gripper_force"],20)
        self.assertEqual(values["gripper_speed"],50)
        self.assertEqual(values["max_velocity"],1.4)
        self.assertEqual(values["gain"],700)
        self.assertEqual(values["lookahead_s"],.03)

    def test_invalid_values_and_cross_field_limits_rejected(self):
        for raw in ({"duration_s":"91"},{"duration_s":"0"},{"duration_s":"nan"},
                    {"gripper_force":"-1"},{"gripper_force":"256"},{"gripper_force":"20.0"},
                    {"gain":"99"},{"gain":"2001"},{"max_velocity":"1.51"},
                    {"max_acceleration":"inf"},{"max_jerk":"1e309"},
                    {"lookahead_s":".029"},{"z_scale":"3.1"},
                    {"min_position_scale":"2","max_position_scale":"1"}):
            with self.subTest(raw=raw), self.assertRaises(ParameterError):resolve_parameters(raw)
        with self.assertRaises(ValueError):resolve_parameters({"host":"not an editable parameter"})

    def test_90_second_boundary_accepted_by_form_config_and_cli(self):
        from teleop_v2.config import ControlConfig
        for seconds in (31,60,90):
            values=resolve_parameters({"duration_s":str(seconds)})
            self.assertEqual(values["duration_s"],seconds)
            ControlConfig(max_duration_s=seconds).validate()
        with self.assertRaises(ParameterError):resolve_parameters({"duration_s":"90.0001"})
        with self.assertRaises(ValueError):ControlConfig(max_duration_s=90.0001).validate()
        spec=importlib.util.spec_from_file_location("release_cli_duration_boundary",ROOT/"teleop_v2.py")
        cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)
        with patch.object(cli,"run_hardware_mode",return_value={"final_state":"PAUSED"}) as hardware:
            self.assertEqual(cli.main(["--mode","hardware","--duration-s","90"]),0)
            self.assertEqual(hardware.call_args.kwargs["duration_s"],90)
            hardware.reset_mock()
            with self.assertRaises(SystemExit) as rejected:cli.main(["--mode","hardware","--duration-s","90.0001"])
            self.assertEqual(rejected.exception.code,2)
            hardware.assert_not_called()

    def test_zero_gripper_value_is_preserved_and_no_shell_text_can_pass(self):
        values=resolve_parameters({"gripper_force":"0","gripper_speed":"0","duration_s":"12.5"})
        self.assertEqual(values["gripper_force"],0)
        self.assertEqual(values["duration_s"],12.5)
        with self.assertRaises(ParameterError):parameter_arguments({"duration_s":"10; echo injected"})
        with self.assertRaises(ParameterError):parameter_arguments({"gain":True})

    def test_script_defaults_and_form_defaults_are_identical(self):
        env={**os.environ,"UR3_RELEASE_PYTHON":sys.executable,"UR3_VIEW":"local",
             "UR3_CAMERA_MODE":"single","UR3_CAMERA_0":"realsense:A","UR3_CAMERA_1":""}
        result=subprocess.run(["bash",str(ROOT/"scripts/start-teleop-release.sh"),"check"],
                              env=env,capture_output=True,text=True,check=True,timeout=10)
        tokens=shlex.split(result.stdout)
        expected=parameter_arguments({})
        for i in range(0,len(expected),2):
            index=tokens.index(expected[i])
            self.assertEqual(tokens[index+1],expected[i+1])

    def test_custom_values_reach_actual_hardware_cli_as_arguments_with_tty_inherited(self):
        spec=importlib.util.spec_from_file_location("release_cli_for_parameters",ROOT/"teleop_v2.py")
        cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)
        values=resolve_parameters({"duration_s":"12","gripper_force":"8","gripper_speed":"25"})
        env={"UR3_CAMERA_0":"realsense:scene","UR3_CAMERA_1":"realsense:wrist","UR3_VIEW":"local"}
        selection=LaunchSelection(values,"dual")
        with patch.dict(os.environ,env):
            command,launch_env=launch_plan(selection,ROOT)
            with patch("teleop_v2.parameter_form.subprocess.run",return_value=SimpleNamespace(returncode=0)) as runner:
                self.assertEqual(start_selection(selection,ROOT),0)
                args,kwargs=runner.call_args
                self.assertEqual(args[0],command)
                self.assertNotIn("shell",kwargs)
                self.assertNotIn("stdin",kwargs)
                self.assertEqual(kwargs["env"]["UR3_CAMERA_MODE"],"dual")
            # Exercise the real CLI parser -> runner kwargs without invoking a physical runner.
            summary={"final_state":"PAUSED","fault_reason":None,"cleanup_errors":[]}
            with patch.object(cli,"run_hardware_mode",return_value=summary) as hardware:
                result=cli.main(["--mode","hardware",*parameter_arguments(values)])
                self.assertEqual(result,0)
                self.assertEqual(hardware.call_args.kwargs["duration_s"],12)
                self.assertEqual(hardware.call_args.kwargs["gripper_force"],8)
                self.assertEqual(hardware.call_args.kwargs["gripper_speed"],25)
                self.assertEqual(hardware.call_args.kwargs["gain"],700)
                self.assertFalse(hardware.call_args.kwargs["save_depth"])
                self.assertEqual(hardware.call_args.kwargs["record_hz"],10.0)
                hardware.reset_mock()
                self.assertEqual(cli.main(["--mode","hardware","--with-depth","--record-hz","25"]),0)
                self.assertTrue(hardware.call_args.kwargs["save_depth"])
                self.assertEqual(hardware.call_args.kwargs["record_hz"],25.0)
                with self.assertRaises(SystemExit) as bad_hz:cli.main(["--mode","hardware","--record-hz","126"])
                self.assertEqual(bad_hz.exception.code,2)

    def test_cancel_does_not_launch_and_invalid_selection_cannot_launch(self):
        spec=importlib.util.spec_from_file_location("configure_dialog_test",ROOT/"scripts/configure-desktop-teleop.py")
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with patch.object(module,"check_desktop_environment"),patch.object(module,"show_parameter_form",return_value=None),\
             patch.object(module,"start_selection") as launch:
            self.assertEqual(module.main(),0)
            launch.assert_not_called()
        with patch("teleop_v2.parameter_form.subprocess.run") as runner:
            with self.assertRaises(ParameterError):start_selection(LaunchSelection({"duration_s":"100"},"dual"),ROOT)
            runner.assert_not_called()


if __name__=="__main__":
    unittest.main()
