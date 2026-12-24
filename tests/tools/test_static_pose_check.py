"""用 R1、L1 两组分次读数和合成样本检查静态姿态对照，不开串口。"""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.wheel_leg import static_pose_check as check
from tools.wheel_leg.generate_motor_readback import source_digests

IMAGES, _ = source_digests()  # 不把公开的测量摘要误当成原图；原图库存在时必须逐张相符。


class StaticPoseCheck(unittest.TestCase):
    def setUp(self):
        d = math.pi / 6
        self.right = {"RB": 1.8926915 + d, "RF": 2.5082020 - d}
        self.left = {"LB": -0.1901655 - d, "LF": -1.1917295 + d}
        self.x, self.down = -20.0, 230 * math.sqrt(3)
        self.length = math.hypot(self.x, self.down)
        self.swing = math.degrees(math.atan2(self.x, self.down))
        self.ready = dict(fixed=True, fresh_disabled=True, reference_checked=True)

    def test_r1_two_displays_after_restart_are_qualitative_only(self):
        root = Path(__file__).resolve().parents[2]
        data = root / "docs/workflow/tickets/MC02-0178-static-geometry-evidence/right-r1.json"
        case = json.loads(data.read_text(encoding="utf-8"))
        self.assertTrue(case["user_confirmations"]["previous_power_cycle_or_restart_since_reference"])
        self.assertIsNone(case["repeat_position_rad"])
        self.assertFalse(case["position_reference_reverified_after_restart"])
        self.assertFalse(case["synchronized_feedback_proven"])
        self.assertIsNone(case["actual_error_mm"])
        for row in case["readings"]:
            self.assertFalse(row["display_enabled"])
            self.assertEqual(row["can_id"], row["mst_id"])
            self.assertEqual(row["sha256"], IMAGES[row["file"]])
        pos = {r["hip"]: r["display_position_rad"] for r in case["readings"]}
        self.assertEqual(pos, {"RB": 1.351377, "RF": 2.958533})
        report = check.preview_pair(pos)
        self.assertFalse(report["reference_verified"])
        self.assertIsNone(report["difference"])
        self.assertIsNone(report["repeat_delta_rad"])
        self.assertFalse(report["motor_output_authorized"])
        self.assertEqual(report["branch"], 1)
        self.assertAlmostEqual(report["other_branch_knee_forward_mm"], 108.747405, places=5)
        expected = case["calculation"]["prediction"]
        for name, value in expected.items():
            self.assertAlmostEqual(report["conditional_prediction"][name], value)
        self.assertLess(expected["knee_forward_mm"], -108)
        self.assertAlmostEqual(expected["length_mm"], 405.053, places=3)

    def test_l1_reads_front_motor_first_but_thigh_is_id_four(self):
        root = Path(__file__).resolve().parents[2]
        data = root / "docs/workflow/tickets/MC02-0178-static-geometry-evidence/left-l1.json"
        case = json.loads(data.read_text(encoding="utf-8"))
        self.assertTrue(case["user_confirmations"]["same_pose"])
        self.assertTrue(case["user_confirmations"]["power_cycle_or_restart_after_r1"])
        self.assertFalse(case["user_confirmations"]["intentionally_matched_to_r1"])
        self.assertFalse(case["synchronized_feedback_proven"])
        self.assertFalse(case["position_reference_reverified_after_restart"])
        self.assertIsNone(case["actual_error_mm"])
        self.assertIsNone(case["repeat_position_rad"])
        rows = case["readings"]
        self.assertEqual([(r["can_id"], r["hip"]) for r in rows], [(1, "LF"), (4, "LB")])
        for row in rows:
            self.assertEqual(row["can_id"], row["mst_id"])
            self.assertFalse(row["display_enabled"])
            self.assertEqual(row["sha256"], IMAGES[row["file"]])
        pos = {r["hip"]: r["display_position_rad"] for r in rows}
        self.assertEqual(pos, {"LF": -1.772907, "LB": 0.238232})
        report = check.preview_pair(pos)
        self.assertEqual(report, check.preview_pair(dict(reversed(list(pos.items())))))
        self.assertIsNone(report["difference"])
        self.assertFalse(report["reference_verified"])
        self.assertFalse(report["motor_output_authorized"])
        predicted = report["conditional_prediction"]
        for name, value in case["calculation"]["prediction"].items():
            self.assertAlmostEqual(predicted[name], value)
        self.assertAlmostEqual(predicted["alpha_deg"], -24.545369, places=5)
        self.assertAlmostEqual(predicted["beta_deg"], 33.299018, places=5)
        self.assertAlmostEqual(predicted["wheel_forward_mm"], 50.015256, places=5)
        self.assertAlmostEqual(predicted["wheel_down_mm"], 399.977043, places=5)
        self.assertLess(predicted["knee_forward_mm"], 0)
        self.assertGreater(report["other_branch_knee_forward_mm"], 0)

    def test_l1_old_endpoint_choices_do_not_explain_away_forward_projection(self):
        root = Path(__file__).resolve().parents[2]
        data = root / "docs/workflow/tickets/MC02-0178-static-geometry-evidence/left-l1.json"
        case = json.loads(data.read_text(encoding="utf-8"))
        old = root / case["calculation"]["reference_file"]
        # 不同主机检出文本的换行符可能不同；参考表按原始 LF 内容复核，PNG 始终逐字节比较。
        normalized = old.read_bytes().replace(b"\r\n", b"\n")
        self.assertEqual(hashlib.sha256(normalized).hexdigest(), case["calculation"]["reference_sha256"])
        with (old.parent / "four-hip-display.csv").open(encoding="utf-8-sig", newline="") as f:
            ends = {r["标签"]: r for r in csv.DictReader(f) if r["标签"] in ("LB", "LF")}
        refs = {}
        for label, row in ends.items():
            self.assertEqual((row["图一姿态"], row["图二姿态"]), ("前平", "后平"))
            # 左侧 q = p0 - p，分别用水平朝前和朝后的旧读数推回正下参考。
            refs[label] = [float(row["图一位置_rad"]) + math.pi / 2,
                           float(row["图二位置_rad"]) - math.pi / 2]
        values = [210 * math.sin(lb - 0.238232) + 250 * math.sin(lf + 1.772907)
                  for lb in refs["LB"] for lf in refs["LF"]]
        limits = case["calculation"]["sensitivity_only"]["four_corner_range"]["wheel_forward_mm"]
        self.assertAlmostEqual(min(values), limits[0])
        self.assertAlmostEqual(max(values), limits[1])
        self.assertGreater(min(values), 46)
        self.assertLess(max(values), 54)
        self.assertIsNone(case["approved_offset_rad"])

    def test_l1_photo_projection_stays_separate_from_metric_error(self):
        root = Path(__file__).resolve().parents[2]
        data = root / "docs/workflow/tickets/MC02-0178-static-geometry-evidence/left-l1.json"
        case = json.loads(data.read_text(encoding="utf-8"))
        photo = case["photo"]
        self.assertEqual(IMAGES[photo["image_file"]], photo["sha256"])
        pts = photo["landmarks_px"]

        def delta(pair):
            a, b = (pts[k] for k in pair)
            return b[0] - a[0], b[1] - a[1]

        self.assertLess(pts["W"][0], pts["H"][0])  # 未镜像左侧视图，画面左边是车头。
        self.assertGreater(pts["K"][0], pts["H"][0])
        for basis, pair in (("sprockets", ("F", "B")), ("rollers", ("F2", "B2"))):
            du, dv = delta(pair)
            tilt = math.degrees(math.atan2(-dv, du))  # 从前轴心看向后轴心，图像 v 轴朝下。
            angles = photo["projection_angles"][basis]
            self.assertAlmostEqual(tilt, angles["reference_tilt_deg"])
            for rod in ("HK", "KW", "HW", "UV", "ST", "HU", "MV"):
                dx, dy = delta(rod)
                angle = math.degrees(math.atan2(-dx, dy)) + tilt
                self.assertAlmostEqual(angle, angles[rod + "_deg"])
        self.assertAlmostEqual(photo["projection_angles"]["sprockets"]["HW_deg"], 7.330312, places=5)
        self.assertAlmostEqual(photo["projection_angles"]["rollers"]["HW_deg"], 6.915709, places=5)
        # 两个表观比例相差约 13%，不能用一个像素比例把这张照片当作毫米测量。
        ratio = (math.hypot(*delta("HK")) / 210) / (math.hypot(*delta("KW")) / 250)
        self.assertAlmostEqual(ratio, photo["scale_diagnostic"]["scale_ratio"])
        self.assertIsNone(photo["absolute_wheel_position_measured_mm"])
        self.assertIsNone(case["actual_error_mm"])
        self.assertFalse(case["qualified_for_calibration"])
        self.assertFalse(case["motor_output_authorized"])

    def test_pair_preview_never_invents_a_missing_channel(self):
        for p in ({"RB": 2}, {"RB": 2, "LF": 2}, {"RF": 0, "RB": 99}):
            with self.assertRaises(ValueError):
                check.preview_pair(p)

    def test_screen_triplet_keeps_both_endpoints_and_never_claims_accuracy(self):
        for p, side in ((self.right, "R"), (self.left, "L")):
            b, f = p[side + "B"], p[side + "F"]
            r = check.display(side, b, f, b + 0.003, **self.ready)
            self.assertEqual(r["id_order"], [3, 2, 3] if side == "R" else [4, 1, 4])
            self.assertAlmostEqual(r["repeat_delta_rad"], 0.003)
            self.assertAlmostEqual(r["first_prediction"]["forward_mm"], -20)
            self.assertAlmostEqual(r["repeat_effect_mm"], 420 * math.sin(0.003 / 2))
            self.assertFalse(r["independent_endpoint"])
            self.assertFalse(r["synchronized_feedback_proven"])
            self.assertFalse(r["motor_output_authorized"])
            self.assertIsNone(r["difference"])

    def test_screen_triplet_needs_fixed_fresh_reference_and_small_change(self):
        for key in self.ready:
            flags = {**self.ready, key: False}
            r = check.display("R", 2.4, 2, 2.4, **flags)
            self.assertIn(key, r["unconfirmed"])
            self.assertIsNone(r["first_prediction"])
        for change in (0.016, -0.02, math.tau):
            r = check.display("R", 2.4, 2, 2.4 + change, **self.ready)
            self.assertIn("repeat_spread", r["unconfirmed"])
            self.assertIsNone(r["repeat_prediction"])
            self.assertAlmostEqual(r["repeat_delta_rad"], change)
        for triplet in (("L", True, 0, 0), ("X", 2, 0, 2), ("R", 2, math.nan, 2), ("R", 0, 0, -13)):
            with self.assertRaises(ValueError):
                check.display(*triplet, **self.ready)

    def test_phone_axis_and_vertical_are_not_the_same_angle(self):
        variants = (("back", self.length, 90 + self.swing), ("polar", self.length, self.swing),
                    ("offset", self.x, self.down))
        for side in (self.left, self.right):
            for args in variants:
                result = check.compare(side, *args, **self.ready)
                self.assertTrue(result["independent_endpoint"])
                self.assertLess(result["difference"]["wheel_distance_mm"], 1e-8)
                self.assertAlmostEqual(result["measured"]["swing_deg"], self.swing)
                self.assertFalse(result["synchronized_feedback_proven"])
                self.assertFalse(result["motor_output_authorized"])

    def test_front_back_flip_is_detected_even_if_length_matches(self):
        result = check.compare(self.right, "front", self.length, 90 + self.swing, **self.ready)
        diff = result["difference"]
        self.assertAlmostEqual(diff["length_mm"], 0)
        self.assertAlmostEqual(diff["wheel_distance_mm"], 40)
        self.assertAlmostEqual(diff["forward_mm"], -40)
        self.assertAlmostEqual(diff["swing_deg"], 2 * self.swing)

    def test_missing_or_unconfirmed_inputs_leave_only_geometry(self):
        for flags in ("fixed", "fresh_disabled", "reference_checked"):
            state = dict(self.ready)
            state[flags] = False
            r = check.compare(self.right, "offset", self.x, self.down, **state)
            self.assertIsNone(r["difference"])
            self.assertIsNone(r["prediction"])
            self.assertIn(flags, r["unconfirmed"])
        for sample in ({}, {"RB": 1.7}):
            result = check.compare(sample, "front", 200, 90, **self.ready)
            self.assertIsNone(result["difference"])
            self.assertAlmostEqual(result["measured"]["forward_mm"], 0)

    def test_without_power_independent_rods_and_ruler_check_geometry_only(self):
        r = check.compare({}, "offset", self.x, self.down, fixed=True, link_angles=(30, -30))
        self.assertLess(r["mechanical"]["difference"]["wheel_distance_mm"], 1e-8)
        self.assertIsNone(r["difference"])
        self.assertFalse(r["mechanical"]["uses_positions"])
        self.assertFalse(r["motor_output_authorized"])
        r = check.compare({}, "offset", -self.x, self.down, fixed=True, link_angles=(30, -30))
        self.assertAlmostEqual(r["mechanical"]["difference"]["wheel_distance_mm"], 40)
        self.assertIsNone(check.compare({}, "offset", 20, 310, link_angles=(30, -30))["mechanical"])
        for rods in ((0, 0), (30, 210), (math.nan, 90)):
            with self.assertRaises(ValueError):
                check.compare({}, "offset", 0, 250, fixed=True, link_angles=rods)

    def test_link_measurement_never_substitutes_for_a_position_pair(self):
        r = check.compare(self.right, "offset", self.x, self.down, fixed=True, link_angles=(30, -30))
        self.assertIsNotNone(r["mechanical"])
        self.assertIsNone(r["prediction"])
        r = check.compare(self.right, "offset", self.x, self.down, **self.ready, link_angles=(29, -30))
        self.assertLess(r["difference"]["wheel_distance_mm"], 1e-8)
        self.assertGreater(r["mechanical"]["difference"]["wheel_distance_mm"], 3)
        with self.assertRaises(ValueError):
            check.compare({}, "rods", 30, -30, fixed=True, link_angles=(30, -30))

    def test_rod_angles_do_not_independently_measure_the_wheel(self):
        r = check.compare(self.right, "rods", 29, -27, **self.ready)
        self.assertFalse(r["independent_endpoint"])
        self.assertAlmostEqual(r["difference"]["alpha_deg"], 1)
        self.assertAlmostEqual(r["difference"]["beta_deg"], -3)
        self.assertNotIn("wheel_distance_mm", r["difference"])

    def test_bad_geometry_or_mixed_pairs_do_not_compute(self):
        for geom in (("polar", 500, 5), ("offset", 10, -2), ("back", 200, 91),
                     ("front", math.nan, 40), ("offset", 0, 40), ("unknown", 1, 2)):
            with self.assertRaises(ValueError):
                check.compare(self.right, *geom, **self.ready)
        for pair in ({"RB": 1, "LF": 2}, {"RF": 1, "RB": math.inf}, {"RF": 1, "RB": 13}):
            with self.assertRaises(ValueError):
                check.compare(pair, "polar", 270, -5, **self.ready)

    def test_singular_prediction_never_reports_a_valid_comparison(self):
        with self.assertRaises(ValueError):
            check.compare({"RB": 1.8926915, "RF": 2.508202}, "offset", 0, 300, **self.ready)


if __name__ == "__main__":
    unittest.main()
