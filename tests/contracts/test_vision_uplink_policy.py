"""哨兵综合视觉的 SP 状态上行必须自动发送，不先等上位机帧。"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[2]


class VisionUplinkPolicyTests(unittest.TestCase):
    def test_commissioning_vision_uplink_is_not_gated_by_received_frames(self):
        source = (ROOT / "application/robot.c").read_text(encoding="utf-8")
        match = re.search(
            r"#if defined\(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL\) \|\| "
            r"defined\(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION\)\n"
            r"(?P<body>.*?)\n#endif\n", source, re.DOTALL)
        self.assertIsNotNone(match, "未找到综合视觉状态上行的发送分支")
        body = match.group("body")
        self.assertRegex(body, r"if \(RobotBuildModuleStarted\(ROBOT_MODULE_VISION\)\)")
        # 两个预设互斥。函数名后缀相同，数子串会把两个入口错判为一拍发两次。
        integrated, separator, gimbal = body.partition("#else")
        self.assertTrue(separator, "未找到独立云台版的上行入口")
        self.assertIn("#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)", integrated)
        calls = re.compile(r"\b(CommissioningIntegratedVisionSend|VisionSend)\s*\(\s*\)\s*;")
        self.assertEqual(calls.findall(integrated), ["CommissioningIntegratedVisionSend"])
        self.assertEqual(calls.findall(gimbal), ["VisionSend"])

        # 综合版先准备同帧姿态。把原来的首帧门控检查延伸到委托函数，不能只看调用位置。
        command = (ROOT / "application/cmd/vehicle/commissioning_integrated_cmd.c").read_text(encoding="utf-8")
        sender = re.search(r"void CommissioningIntegratedVisionSend\(void\)\s*\{(.*?)\n\}", command, re.DOTALL)
        self.assertIsNotNone(sender, "未找到综合版实际组帧函数")
        self.assertEqual(calls.findall(sender.group(1)), ["VisionSend"])
        for gate in ("VisionGetStatus", "VisionGetSnapshot", "has_valid_frame", "rx_count", "online"):
            self.assertNotIn(gate, body + sender.group(1), f"自动上行分支不应再被 {gate} 门控")

    def test_diagnostic_task_keeps_the_200hz_period(self):
        source = (ROOT / "framework/runtime/tasks/robot_monitor_plan.c").read_text(encoding="utf-8")
        self.assertRegex(source, r"#define ROBOT_DIAGNOSTIC_PERIOD_MS 5u")


if __name__ == "__main__":
    unittest.main()
