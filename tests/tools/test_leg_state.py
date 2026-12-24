"""用独立的几何、时间差和归档位置检查车体系状态。所有速度都是合成值。"""
import json
import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.wheel_leg import leg_kinematics as kin, leg_state


class LegStateTest(unittest.TestCase):
    def test_forward_and_retract(self):
        length = math.hypot(0.25, 0.21)
        s = leg_state.from_angles(0, math.pi / 2, 2, -1)
        self.assertAlmostEqual(s["length_m"], length)
        self.assertAlmostEqual(s["swing_rad"], math.atan2(0.25, 0.21))
        self.assertAlmostEqual(s["length_rate_m_s"], 0.1575 / length)
        self.assertAlmostEqual(s["swing_rate_rad_s"], 0.0257 / length**2)
        rev = leg_state.from_angles(0, math.pi / 2, -2, 1)
        for key in ("length_rate_m_s", "swing_rate_rad_s"):
            self.assertAlmostEqual(rev[key], -s[key])

    def test_common_rate_across_angle_cut(self):
        a = math.pi - math.atan2(0.25, 0.21)
        results = [leg_state.from_angles(a+t, a+t+math.pi/2, 2, 2) for t in (-1e-5, 1e-5)]
        self.assertGreater(results[0]["swing_rad"], 3.14)
        self.assertLess(results[1]["swing_rad"], -3.14)
        for s in results:
            self.assertAlmostEqual(s["length_rate_m_s"], 0)
            self.assertAlmostEqual(s["swing_rate_rad_s"], 2)

    def test_direct_timed_projection_difference(self):
        rng = random.Random(174)
        for _ in range(500):
            a = rng.uniform(-math.pi, math.pi)
            b = a + rng.choice((-1, 1)) * rng.uniform(0.1, math.pi - 0.1)
            u, v = rng.uniform(-5, 5), rng.uniform(-5, 5)
            s = leg_state.from_angles(a, b, u, v)
            dt = 1e-6
            plus, minus = (kin.forward(a+t*u, b+t*v) for t in (dt, -dt))
            dl = plus["length_m"] - minus["length_m"]
            ds = math.remainder(plus["swing_rad"] - minus["swing_rad"], math.tau)
            self.assertAlmostEqual(s["length_rate_m_s"], dl/(2*dt), delta=2e-9)
            self.assertAlmostEqual(s["swing_rate_rad_s"], ds/(2*dt), delta=1e-7)

    def test_archived_positions_only_with_synthetic_rates(self):
        root = kin.ZERO_FILE.parent.parent / "MC02-0178-static-geometry-evidence"
        for name in ("left-l1.json", "right-r1.json"):
            case = json.loads((root / name).read_text(encoding="utf-8"))
            self.assertFalse(case["synchronized_feedback_proven"])
            pos = {r["hip"]: r["display_position_rad"] for r in case["readings"]}
            angles = kin.estimate(pos)
            # 截图分次读取，不能拿画面里的速度组成同一时刻的样本。
            s = leg_state.from_angles(angles["alpha_rad"], angles["beta_rad"], 0, 0)
            prior = case["calculation"]["prediction"]
            self.assertAlmostEqual(s["length_m"]*1000, prior["length_mm"])
            self.assertAlmostEqual(math.degrees(s["swing_rad"]), prior["swing_deg"])
            self.assertEqual(s["length_rate_m_s"], 0)
            self.assertEqual(s["swing_rate_rad_s"], 0)

    def test_reject_invalid_rates_and_collinear_inputs(self):
        for args in ((0, 0, 1, 1), (0, math.pi-1e-7, 1, 1), (True, 1, 2, 3),
                     (math.nan, 1, 2, 3), (0, 1, math.inf, 0), (0, 1, 1, -math.inf),
                     (0, math.pi - 0.01, 0, sys.float_info.max)):
            with self.assertRaises(ValueError):
                leg_state.from_angles(*args)


if __name__ == "__main__":
    unittest.main()
