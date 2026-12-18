"""视觉云台专用 ELF 必须有 USB/SP 控制入口，且不能链接底盘或发射入口。"""
import contextlib
import importlib.util
import io
from pathlib import Path
import subprocess
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location(
    "vision_gimbal_profile", ROOT / "tools/workflow/check_firmware_profile.py")
profile = importlib.util.module_from_spec(spec)
spec.loader.exec_module(profile)


class VisionGimbalProfile(unittest.TestCase):
    def symbols(self):
        # 用工具要求的最小符号集合模拟已链接 ELF，不依赖本机交叉编译器。
        return (profile.CONSUMERS | profile.STARTUP_DIAGNOSTICS |
                profile.COMMISSIONING_VISION_GIMBAL_ACTUATORS | {
                    "VisionInit", "VisionSend", "MX_USB_DEVICE_Init",
                    "RobotCommissioningGimbalCycle"})

    def check(self, symbols, name="Basic_Framework_MC02_commissioning_vision_gimbal.elf"):
        nm = "\n".join("08000000 T " + symbol for symbol in symbols)
        argv = ["check", name, "--profile", "commissioning",
                "--commissioning-target", "vision_gimbal"]
        with (mock.patch.object(sys, "argv", argv),
              mock.patch.object(profile.subprocess, "run",
                                return_value=subprocess.CompletedProcess([], 0, nm, "")),
              contextlib.redirect_stdout(io.StringIO()),
              contextlib.redirect_stderr(io.StringIO())):
            profile.main()

    def test_minimal_vision_gimbal_is_accepted(self):
        self.check(self.symbols())

    def test_required_entry_points_cannot_be_missing(self):
        for symbol in ("VisionInit", "VisionSend", "CommissioningVisionGimbalCmdTask",
                       "MX_USB_DEVICE_Init"):
            with self.subTest(symbol=symbol), self.assertRaisesRegex(SystemExit, "missing"):
                self.check(self.symbols() - {symbol})

    def test_other_motion_and_shooter_entries_are_rejected(self):
        for symbol in ("ChassisInit", "ChassisTask", "ShootInit", "ShootTask",
                       "CommissioningGimbalCmdTask", "RobotCMDTask"):
            with self.subTest(symbol=symbol), self.assertRaisesRegex(SystemExit, "forbidden"):
                self.check(self.symbols() | {symbol})

    def test_named_artifact_is_required(self):
        with self.assertRaises(SystemExit):
            self.check(self.symbols(), "Basic_Framework_MC02_commissioning_gimbal.elf")


if __name__ == "__main__":
    unittest.main()
