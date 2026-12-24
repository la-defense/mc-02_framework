"""复算四髋截图和右腿两组复测，另用模拟读数检验手机倾角法。不访问设备。"""
import csv
import json
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import hip_angle_check as check
from tools.wheel_leg.generate_motor_readback import source_digests

IMAGES, _ = source_digests()  # 公开检出比对清单；有本机原图库时同时核对全部字节。

EVIDENCE = ROOT / "docs/workflow/tickets/MC02-0178-hip-capture-evidence"


def simulated(theta, *, sign=1, zero=2.5, tilt_error=0):
    """模拟一根真实下倾 theta 度的杆。量具偏差只加在读数上，不改变模拟位置。"""
    return f"{theta+tilt_error}:{zero + sign * math.radians(90-theta)}"


class PhoneAngleTests(unittest.TestCase):
    def test_lb_does_not_fold_more_than_half_a_turn_to_the_other_side(self):
        record = json.loads((EVIDENCE / "lb-display.json").read_text(encoding="utf-8"))
        self.assertTrue(record["user_confirmations"]["front_to_back_via_down"])
        forward, rear = record["readings"]
        pf, pr = forward["display_position_rad"], rear["display_position_rad"]
        self.assertEqual((pf, pr), (-1.771000, 1.390669))
        self.assertGreater(pr - pf, math.pi)
        # 经过正下的顺序由现场确认。若先将显示值差压到 ±π，增量就会变负，方向也会判反。
        self.assertLess(check.cal.wrap(pr - pf), 0)
        with self.assertRaisesRegex(ValueError, "半圈"):
            check.assess("LB", [f"0:{pf}", f"后0:{pr}"], nominal=True)
        self.assertIsNone(record["offline_comparison"]["measured_down_rad"])
        self.assertIsNone(record["approved_offset_rad"])

    def test_four_hip_table_preserves_observations_separately_from_estimates(self):
        with (EVIDENCE / "four-hip-display.csv").open(encoding="utf-8-sig", newline="") as src:
            summary = list(csv.DictReader(src))
        # 右侧各有两批记录，不能按表格行号认电机，也不能用新一行覆盖第一组。
        expected = {("LF", "首测"): 1, ("RF", "首测"): 2, ("RB", "首测"): 3,
                    ("LB", "首测"): 4, ("RF", "复测"): 2, ("RB", "复测"): 3}
        self.assertCountEqual([(r["标签"], r["批次"]) for r in summary], list(expected))
        for report in summary:
            label, series = report["标签"], report["批次"]
            motor = expected[label, series]
            suffix = "-repeat" if series == "复测" else ""
            name = f"{label.lower()}{suffix}-display.json"
            rec = json.loads((EVIDENCE / name).read_text(encoding="utf-8"))
            self.assertEqual((rec["hip"], int(report["CAN_ID"]), int(report["MST_ID"])), (label, motor, motor))
            self.assertFalse(rec["qualified_for_calibration"] or rec["motor_output_authorized"])
            self.assertEqual(report["控制可用"], "否")
            self.assertIsNone(rec["approved_offset_rad"])
            a, b = rec["readings"]
            for prefix, sample in (("图一", a), ("图二", b)):
                self.assertEqual((sample["can_id"], sample["mst_id"]), (motor, motor))
                self.assertEqual(IMAGES[sample["file"]], sample["sha256"])
                self.assertEqual(report[prefix+"姿态"], sample["pose"])
                self.assertEqual(float(report[prefix+"位置_rad"]), sample["display_position_rad"])
            # 各自按确认的路径计算，用原始增量比较名义跨度，不能先取最短弧。
            pa, pb = a["display_position_rad"], b["display_position_rad"]
            qa, qb = a["nominal_q_deg"], b["nominal_q_deg"]
            sign = 1 if (pb-pa)*(qb-qa) > 0 else -1
            z = (pa + pb - sign * math.radians(qa + qb)) / 2
            difference = abs(math.degrees(pb-pa)) - abs(qb-qa)
            self.assertEqual(report["朝前时位置"], "增大" if sign == 1 else "减小")
            self.assertAlmostEqual(float(report["跨度差_deg"]), difference, places=5)
            self.assertAlmostEqual(float(report["两点估计正下_rad"]), z, places=8)
            self.assertEqual(report["正下实测_rad"], f"{pa:.6f}" if qa == 0 else "")

    def test_rf_second_series_preserves_occlusion_and_compares_only_like_poses(self):
        first = json.loads((EVIDENCE / "rf-display.json").read_text(encoding="utf-8"))
        repeat = json.loads((EVIDENCE / "rf-repeat-display.json").read_text(encoding="utf-8"))
        self.assertTrue(repeat["user_confirmations"]["same_power_and_zero_as_first_RF_pair"])
        self.assertTrue(repeat["user_confirmations"]["front_to_back_via_down"])
        down, old_front = first["readings"]
        front, back = repeat["readings"]
        # 图一右下角被通知遮挡。未使能来自现场回答，定时发送一栏不能照搬图二。
        self.assertIsNone(front["display_enabled"])
        self.assertFalse(front["reported_enabled"])
        self.assertIsNone(front["display_send_period_ms"])
        self.assertIsNone(front["display_periodic_send_checked"])
        self.assertFalse(back["display_enabled"])
        self.assertTrue(down["display_enabled"])
        pf, pb = front["display_position_rad"], back["display_position_rad"]
        self.assertEqual((pf, pb), (4.088465, 0.927939))
        self.assertLess(pb - pf, -math.pi)
        with self.assertRaisesRegex(ValueError, "半圈"):
            check.assess("RF", [f"0:{pf}", f"后0:{pb}"], nominal=True)
        z = (pf + pb) / 2
        comparison = repeat["previous_series_comparison"]
        self.assertIsNone(repeat["offline_comparison"]["measured_down_rad"])
        self.assertIsNone(comparison["pooled_estimate_rad"])
        self.assertAlmostEqual(z, 2.508202)
        prior = old_front["display_position_rad"]
        self.assertAlmostEqual(math.degrees(pf - prior), comparison["repeat_forward_minus_previous_forward_deg"])
        self.assertAlmostEqual(math.degrees(prior - z) - 90, comparison["previous_forward_minus_prediction_deg"])
        gap = z - down["display_position_rad"]
        self.assertAlmostEqual(math.degrees(gap), comparison["repeat_midpoint_minus_previous_down_deg"])
        self.assertGreater(gap, check.cal.MAX_ERROR)

    def test_right_thigh_repeat_starts_at_back_unlike_the_other_three(self):
        first = json.loads((EVIDENCE / "rb-display.json").read_text(encoding="utf-8"))
        second = json.loads((EVIDENCE / "rb-repeat-display.json").read_text(encoding="utf-8"))
        self.assertTrue(second["user_confirmations"]["same_power_and_zero_as_first_RB_pair"])
        self.assertTrue(second["user_confirmations"]["back_to_front_via_down"])
        self.assertTrue(all(r["display_enabled"] for r in first["readings"]))
        self.assertTrue(all(r["display_enabled"] is False for r in second["readings"]))
        self.assertEqual([r["pose"] for r in second["readings"]], ["后平", "前平"])
        back, front = (r["display_position_rad"] for r in second["readings"])
        self.assertEqual((back, front), (0.312238, 3.473145))
        self.assertGreater(front - back, math.pi)
        # 方向来自用户确认的转动路径；自动流程依然拒绝只有半圈端点的输入。
        with self.assertRaisesRegex(ValueError, "半圈"):
            check.assess("RB", [f"后0:{back}", f"0:{front}"], nominal=True)
        down, old_front = (r["display_position_rad"] for r in first["readings"])
        z = (front + back) / 2
        self.assertAlmostEqual(z, 1.8926915)
        self.assertIsNone(second["offline_comparison"]["measured_down_rad"])
        prior = second["previous_series_comparison"]
        self.assertAlmostEqual(math.degrees(z - down), prior["repeat_midpoint_minus_previous_down_deg"])
        self.assertAlmostEqual(math.degrees(front - old_front), prior["repeat_forward_minus_previous_forward_deg"])
        self.assertIsNone(prior["pooled_estimate_rad"])

    def test_original_images_and_nominal_axes_have_no_authority(self):
        for label, tag, gap in (("RF", 2, 3.023193082), ("RB", 3, -1.74169583)):
            data = json.loads((EVIDENCE / f"{label.lower()}-display.json").read_text(encoding="utf-8"))
            pairs = []
            for row in data["readings"]:
                self.assertEqual((row["can_id"], row["mst_id"]), (tag, tag))
                self.assertEqual(IMAGES[row["file"]], row["sha256"])
                pairs.append(f"{90-row['nominal_q_deg']}:{row['display_position_rad']}")
            r = check.assess(label, pairs, nominal=True)
            self.assertEqual(r["observed_sign"], 1)
            self.assertAlmostEqual(r["span_error_deg"], gap, places=7)
            expected = data["offline_comparison"]["equal_weight_unit_gain_zero_estimate_rad"]
            self.assertAlmostEqual(r["diagnostic_zero_rad"], expected, places=8)
            self.assertEqual("ab_mismatch" in r["issues"], label == "RF")
            self.assertIn("nominal_only", r["issues"])
            self.assertIn("no_holdout", r["issues"])
            self.assertIsNone(r["approved_offset_rad"])
            self.assertFalse(r["motor_output_authorized"])

    def test_lf_front_back_span_needs_a_third_non_opposite_reference(self):
        data = json.loads((EVIDENCE / "lf-display.json").read_text(encoding="utf-8"))
        self.assertTrue(data["user_confirmations"]["front_to_back_via_down"])
        f, b = data["readings"]
        for row in (f, b):
            self.assertEqual((row["can_id"], row["mst_id"]), (1, 1))
            self.assertFalse(row["display_enabled"])
            self.assertEqual(IMAGES[row["file"]], row["sha256"])
        pf, pb = f["display_position_rad"], b["display_position_rad"]
        # 已知经下半圈，前到后的杆角变化是 −π。只核对手算，不改变半圈自动拒绝规则。
        zf, zb = pf + math.pi/2, pb - math.pi/2
        note = data["offline_comparison"]
        self.assertAlmostEqual((zf + zb) / 2, note["equal_weight_unit_gain_zero_estimate_rad"])
        self.assertAlmostEqual(math.degrees(pb - pf), 179.37985033)
        self.assertIsNone(note["measured_down_rad"])
        self.assertIsNone(data["approved_offset_rad"])
        for pair in ([f"0:{pf}", f"后0:{pb}"], ["0:-2.7", "后0:0.3"]):
            with self.assertRaisesRegex(ValueError, "半圈"):
                check.assess("LF", pair, nominal=True)

    def test_back_down_angle_needs_a_rear_label(self):
        # 前下、后下同读 30°，对应的车体角为 +60° 和 −60°，而不是同一个点。
        pairs = [simulated(30, sign=-1), "后30:" + str(2.5+math.pi/3), simulated(85, sign=-1)]
        r = check.assess("LF", pairs)
        self.assertEqual([p["q_deg"] for p in r["poses"]], [60, -60, 5])
        self.assertEqual(r["issues"], [])
        self.assertEqual(r["observed_sign"], -1)
        self.assertAlmostEqual(r["diagnostic_zero_rad"], 2.5)

    def test_non_cardinal_angles_both_directions_and_continuous_turn(self):
        for sign in (1, -1):
            pairs = [simulated(a, sign=sign, zero=6.6) for a in (72.3, 17.8, 43)]
            for a, b in (pairs[:2], pairs[1::-1]):
                r = check.assess("RF", [a, b, pairs[2]])
                self.assertEqual(r["observed_sign"], sign)
                self.assertAlmostEqual(r["diagnostic_zero_rad"], 6.6)
                self.assertAlmostEqual(r["holdout_error_deg"], 0)
                self.assertEqual(r["issues"], [])
                self.assertFalse(r["motor_output_authorized"])
                self.assertIsNone(r["approved_offset_rad"])

    def test_middle_reading_does_not_hide_large_spread(self):
        b, c = simulated(20), simulated(44)
        p = simulated(70).split(":")[1]
        r = check.assess("RF", [f"70.2,69.9,70:{p}", b, c])
        self.assertAlmostEqual(r["diagnostic_zero_rad"], 2.5)
        self.assertAlmostEqual(r["poses"][0]["spread_deg"], .3)
        self.assertFalse(r["issues"])
        r = check.assess("RF", [f"69.9,70,75:{p}", b, c])
        self.assertIn("angle_spread", r["issues"])

    def test_holdout_cannot_change_estimate_or_rescue_bad_endpoints(self):
        a, b, c = [simulated(t) for t in (70, 20, 40)]
        r = check.assess("RF", [a, b, simulated(40, tilt_error=4)])
        self.assertAlmostEqual(r["diagnostic_zero_rad"], 2.5)
        self.assertIn("holdout_error", r["issues"])
        self.assertIn("holdout_not_independent", check.assess("RF", [a, b, a])["issues"])
        r = check.assess("RF", [a, simulated(20, tilt_error=3), c])
        self.assertIn("ab_mismatch", r["issues"])
        self.assertIsNone(r["holdout_error_deg"])

    def test_a_shared_reference_error_can_survive_the_holdout(self):
        r = check.assess("RB", [simulated(t, tilt_error=3) for t in (65, 20, 40)])
        self.assertEqual(r["issues"], [])
        self.assertAlmostEqual(math.degrees(r["diagnostic_zero_rad"] - 2.5), 3)
        self.assertIsNone(r["approved_offset_rad"])

    def test_invalid_position_small_arc_and_restart_are_rejected(self):
        for pair in ("91:2", "-4:2", "0:13", "nan:2", "0:-inf", "1,2:2", "40", "30:2:3"):
            with self.subTest(pair=pair), self.assertRaises(ValueError):
                check.assess("RF", [pair, "45:3"])
        for invalid in ([], ["50:3"], ["0:2"]*4, ["70:1", "65:1.1"], ["70:1", "20:7.8"]):
            with self.assertRaises(ValueError):
                check.assess("RF", invalid)
        with self.assertRaises(ValueError):
            check.assess("RW", ["70:1", "20:1.9"])
