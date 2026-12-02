"""检查整车ELF必须包含统一入口，并拒绝发射、旧命令入口和独立底盘任务。"""
import contextlib
import importlib.util
import io
from pathlib import Path
import subprocess
import sys
import unittest
from unittest import mock
ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("vehicle_profile_check", ROOT / "tools/workflow/check_firmware_profile.py")
profile = importlib.util.module_from_spec(spec)
spec.loader.exec_module(profile)

class VehicleFirmwareProfileTest(unittest.TestCase):
    def functions(self):
        return (profile.CONSUMERS | profile.STARTUP_DIAGNOSTICS | profile.COMMISSIONING_VEHICLE_ACTUATORS |
                {"RobotCommissioningVehicleCycle", "RobotCanRuntimeInstall", "ChassisMotionDiagnosticInit"})

    def run_profile(self, functions, target="both"):
        nm = "\n".join(f"08000000 T {name}" for name in sorted(functions))
        args = ["check_firmware_profile.py", "/tmp/Basic_Framework_MC02_commissioning_vehicle.elf",
                "--profile", "commissioning", "--commissioning-target", target]
        with mock.patch.object(sys, "argv", args), mock.patch.object(profile.subprocess, "run",
                return_value=subprocess.CompletedProcess([], 0, nm, "")), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            profile.main()

    def test_unified_vehicle_is_accepted(self):
        self.run_profile(self.functions())

    def test_shooter_and_competing_command_owners_are_rejected(self):
        for function in ("ShootInit", "ShootTask", "RobotCMDTask", "CommissioningChassisCmdTask", "CommissioningGimbalCmdTask"):
            with self.subTest(function=function), self.assertRaisesRegex(SystemExit, "forbidden"):
                self.run_profile(self.functions() | {function})

    def test_independent_chassis_task_is_rejected(self):
        with self.assertRaisesRegex(SystemExit, "same 1ms pipeline"):
            self.run_profile(self.functions() | {"StartCHASSISTASK"})

    def test_missing_joint_owner_is_rejected(self):
        with self.assertRaisesRegex(SystemExit, "missing"):
            self.run_profile(self.functions() - {"CommissioningVehicleCmdTask"})

    def test_vehicle_cannot_be_mislabelled_as_gimbal_only(self):
        with self.assertRaises(SystemExit):
            self.run_profile(self.functions(), "gimbal")

if __name__ == "__main__":
    unittest.main()
