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
        self.assertEqual(body.count("VisionSend()"), 1)
        self.assertRegex(body, r"if \(RobotBuildModuleStarted\(ROBOT_MODULE_VISION\)\)")
        for gate in ("VisionGetStatus", "has_valid_frame", "rx_count", "online"):
            self.assertNotIn(gate, body, f"自动上行分支不应再被 {gate} 门控")

    def test_diagnostic_task_keeps_the_200hz_period(self):
        source = (ROOT / "application/robot_monitor_plan.c").read_text(encoding="utf-8")
        self.assertRegex(source, r"#define ROBOT_DIAGNOSTIC_PERIOD_MS 5u")


if __name__ == "__main__":
    unittest.main()
