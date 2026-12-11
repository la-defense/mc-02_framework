"""截图配置、未确认项和只读C表的一致性回归，不连接硬件。"""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("wheel_leg_readback", ROOT / "tools/wheel_leg/generate_motor_readback.py")
generator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(generator)


class WheelLegReadbackTests(unittest.TestCase):
    def setUp(self):
        self.record = generator.load_record(generator.DEFAULT_INPUT)

    def validate_mutated(self, record):
        """只在额外临时文件中验证拒绝规则，保留仓库原记录。"""
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "record.json"
            path.write_text(json.dumps(record), encoding="utf-8")
            return generator.load_record(path)

    def test_visible_readback_and_position_mapping(self):
        self.assertTrue(self.record["position_mapping_confirmed"])
        self.assertEqual([m["can_id"] for m in self.record["hips"]], [1, 2, 3, 4])
        self.assertEqual([m["identified_inertia_kg_m2"] for m in self.record["hips"]],
                         ["0.000254155", "0.000232423", "0.00022797", "0.000237646"])
        self.assertEqual([m["speed_limit_raw"] for m in self.record["hips"]], ["600", "144.322", "140.54", "145.61"])

    def test_unknown_values_not_filled_with_defaults(self):
        shared = self.record["shared_ui_readback"]
        for field in ("kp_max_raw", "kd_max_raw", "firmware_revision", "ki_current_raw", "ki_velocity_raw", "fbw_raw"):
            self.assertIsNone(shared[field])
        self.assertEqual(shared["kt_out_raw"], "0")
        self.assertEqual(shared["can_timeout_raw"], 0)
        self.assertEqual([m["observed_can_bitrate_bps"] for m in self.record["hips"]], [1000000, None, None, None])

    def test_generated_header_matches_record(self):
        digest = hashlib.sha256(generator.DEFAULT_INPUT.read_text(encoding="utf-8").encode("utf-8")).hexdigest()
        self.assertEqual(generator.DEFAULT_OUTPUT.read_text(encoding="utf-8"), generator.render(self.record, digest))

    def test_enabling_runtime_is_rejected(self):
        for flag in ("runtime_outputs_enabled", "runtime_driver_binding_enabled", "driver_profile_compatible"):
            record = copy.deepcopy(self.record)
            record[flag] = True
            with self.assertRaises(ValueError):
                self.validate_mutated(record)

    def test_duplicate_id_and_unknown_zero_bitrate_rejected(self):
        record = copy.deepcopy(self.record)
        record["hips"][1]["can_id"] = 1
        with self.assertRaises(ValueError):
            self.validate_mutated(record)
        record = copy.deepcopy(self.record)
        record["hips"][1]["observed_can_bitrate_bps"] = 0
        with self.assertRaises(ValueError):
            self.validate_mutated(record)

    def test_nonfinite_parameter_and_changed_image_rejected(self):
        record = copy.deepcopy(self.record)
        record["hips"][0]["phase_resistance_mohm"] = "NaN"
        with self.assertRaises(ValueError):
            self.validate_mutated(record)
        record = copy.deepcopy(self.record)
        record["hips"][0]["source_image"]["sha256"] = "0" * 64
        with self.assertRaises(ValueError):
            self.validate_mutated(record)


if __name__ == "__main__":
    unittest.main()
