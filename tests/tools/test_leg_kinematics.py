"""核对四路临时零位和离线几何。实测只作单通道核算，整腿样本均为合成。"""
import json
import math
from pathlib import Path
import random
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import leg_kinematics as leg

EVIDENCE = ROOT / "docs/workflow/tickets/MC02-0178-hip-capture-evidence"


class ProvisionalPositions(unittest.TestCase):
    def test_midpoints_sources_direction_and_no_authority(self):
        table = json.loads((EVIDENCE / "four-hip-zero-estimates.json").read_text(encoding="utf-8"))
        self.assertEqual(table["status"], "offline_estimates_only")
        self.assertIsNone(table["approved_offset_rad"])
        for key in ("synchronized_pose_available", "validated_after_restart",
                    "qualified_for_calibration", "motor_output_authorized"):
            self.assertIs(table[key], False)
        expected = {"LF": (1, -1, -1.1917295), "RF": (2, 1, 2.5082020),
                    "RB": (3, 1, 1.8926915), "LB": (4, -1, -0.1901655)}
        self.assertEqual(set(table["channels"]), set(expected))
        for label, (motor, sign, zero) in expected.items():
            rec = table["channels"][label]
            self.assertEqual((rec["id"], rec["sign"], rec["p0_rad"]), (motor, sign, zero))
            self.assertEqual(rec["intercept_rad"], -sign * zero)
            source = json.loads((EVIDENCE / rec["source_file"]).read_text(encoding="utf-8"))
            self.assertEqual(source["hip"], label)
            self.assertEqual(rec["segment"], source["segment"])
            a, b = source["readings"]
            self.assertEqual({a["nominal_q_deg"], b["nominal_q_deg"]}, {90, -90})
            pa, pb = a["display_position_rad"], b["display_position_rad"]
            self.assertAlmostEqual((pa + pb) / 2, zero)
            self.assertAlmostEqual(abs(math.degrees(pb - pa)), rec["observed_span_deg"], places=6)
            for sample in (a, b):
                self.assertIs(sample.get("reported_enabled", sample["display_enabled"]), False)
                # 两端相对于 ±90° 的偏离应各为跨度差的一半，不对读数另做比例缩放。
                q = math.degrees(leg.angle(rec, sample["display_position_rad"]))
                gap = abs(q - sample["nominal_q_deg"])
                self.assertAlmostEqual(gap, abs(rec["span_minus_180_deg"]) / 2, places=6)
            if label[0] == "R":
                first = json.loads((EVIDENCE / f"{label.lower()}-display.json").read_text(encoding="utf-8"))
                down = first["readings"][0]["display_position_rad"]
                self.assertEqual(rec["prior_down_reading_rad"], down)
                self.assertAlmostEqual(math.degrees(zero - down), rec["p0_minus_prior_down_deg"], places=6)
            else:
                self.assertIsNone(rec["prior_down_reading_rad"])

    def test_mirror_mapping_preserves_both_absolute_angles(self):
        # 合成同一姿态：大腿向前 30°，小腿向后 30°。两侧的读数变化方向相反。
        d = math.pi / 6
        left = leg.estimate({"LF": -1.1917295 + d, "LB": -0.1901655 - d})
        right = leg.estimate({"RB": 1.8926915 + d, "RF": 2.5082020 - d})
        for pose in (left, right):
            self.assertAlmostEqual(pose["alpha_rad"], d)
            self.assertAlmostEqual(pose["beta_rad"], -d)
            self.assertAlmostEqual(pose["x_m"], -0.020)
            self.assertAlmostEqual(pose["z_m"], -0.460 * math.cos(d))
            self.assertAlmostEqual(pose["length_m"], math.hypot(pose["x_m"], pose["z_m"]))
            self.assertAlmostEqual(pose["swing_rad"], math.atan2(pose["x_m"], -pose["z_m"]))
            self.assertFalse(pose["singular"])
            self.assertIs(pose["motor_output_authorized"], False)

    def test_reject_wrong_channels_missing_or_invalid_values(self):
        for pos in ({}, {"LF": 1}, {"LB": 0, "RF": 0}, {"RB": 0, "RF": 0, "LF": 0},
                    {"RB": 12.501, "RF": 0}, {"LB": False, "LF": 0}, {"LB": math.nan, "LF": 0}):
            with self.subTest(pos=pos), self.assertRaises(ValueError):
                leg.estimate(pos)


class LegGeometry(unittest.TestCase):
    def test_saved_cad_pose_uses_front_arm_for_shank_direction(self):
        # 直接取原部件轴心。这里只把 CAD 的 Y、Z 当作平面两轴，不推断实车的安装朝向。
        path = EVIDENCE.parent / "MC02-0178-leg-observation-evidence" / "cad-axes.json"
        parts = json.loads(path.read_text(encoding="utf-8"))["parts"]
        axes = {key: next(p["axes"][key]["YZ_mm"] for p in parts if key in p["axes"])
                for key in "HKUW"}
        hx, hz = axes["H"]

        def angle_at_hip(point):
            x, z = axes[point]
            return math.atan2(x - hx, hz - z)

        # 输入只看 HK、HU，独立取 W 作为预期结果，不用轮心反算 β。
        pose = leg.forward(angle_at_hip("K"), angle_at_hip("U"))
        want = (axes["W"][0] - hx, axes["W"][1] - hz)
        actual = (1000 * pose["x_m"], 1000 * pose["z_m"])
        self.assertLess(math.dist(actual, want), 0.001)
        self.assertAlmostEqual(pose["length_m"] * 1000, 144.6423, delta=0.001)

    def test_geometry_limits_and_invalid_branch(self):
        # 两杆共线时轮心仍有几何位置，但不能选定弯曲分支或反求两杆角。
        for beta in (0, math.pi):
            pose = leg.forward(0, beta)
            self.assertTrue(pose["singular"])
            with self.assertRaises(ValueError):
                leg.inverse(pose["x_m"], pose["z_m"], 1)
        for args in ((0, 0, 1), (0, -0.47, -1), (0, -0.3, 0), (0, -0.3, True),
                     (0, -0.04, 1), (0.46, 0, 1), (math.inf, 0, 1), (math.nan, 0, -1)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                leg.inverse(*args)
        for fn in (leg.forward, leg.jacobian):
            with self.assertRaises(ValueError):
                fn(0, math.nan)

    def test_both_branches_and_equal_turn(self):
        for side in (-1, 1):
            a, b = leg.inverse(0, -0.30, side)
            self.assertGreater(side * math.sin(b - a), 0)
            p = leg.forward(a, b)
            self.assertAlmostEqual(p["x_m"], 0)
            self.assertAlmostEqual(p["z_m"], -0.30)
            q = leg.forward(a + 0.4, b + 0.4)
            self.assertAlmostEqual(q["swing_rad"], 0.4)
            self.assertAlmostEqual(q["length_m"], p["length_m"])

    def test_10000_round_trips_and_virtual_work(self):
        rng = random.Random(174)
        h = 1e-6
        for i in range(10000):
            # 数学测试覆盖两支以及 ±π 跨界，刻意离开两杆共线点。并非实车行程。
            a = rng.uniform(-math.pi, math.pi)
            branch = 1 if i % 2 else -1
            b = a + branch * rng.uniform(0.05, math.pi - 0.05)
            w = leg.forward(a, b)
            aa, bb = leg.inverse(w["x_m"], w["z_m"], branch)
            self.assertLess(abs(math.remainder(aa - a, math.tau)), 1e-10)
            self.assertLess(abs(math.remainder(bb - b, math.tau)), 1e-10)
            (xa, xb), (za, zb) = leg.jacobian(a, b)
            # 两个随机微动投到 x、z，另用两次正解差分，避免拿同一个雅可比自证。
            da, db = rng.uniform(-1, 1), rng.uniform(-1, 1)
            plus = leg.forward(a+h*da, b+h*db)
            minus = leg.forward(a-h*da, b-h*db)
            dx = (plus["x_m"] - minus["x_m"]) / (2*h)
            dz = (plus["z_m"] - minus["z_m"]) / (2*h)
            self.assertAlmostEqual(xa*da + xb*db, dx, delta=3e-10)
            self.assertAlmostEqual(za*da + zb*db, dz, delta=3e-10)
            fx, fz = rng.uniform(-1, 1), rng.uniform(-1, 1)
            work = (fx*xa + fz*za)*da + (fx*xb + fz*zb)*db
            self.assertAlmostEqual(work, fx*dx + fz*dz, delta=5e-10)


if __name__ == "__main__":
    unittest.main()
