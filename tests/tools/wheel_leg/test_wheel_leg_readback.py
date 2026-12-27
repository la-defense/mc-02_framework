"""截图配置、未确认项和只读C表的一致性回归，不连接硬件。"""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location("wheel_leg_readback", ROOT / "tools/wheel_leg/generate_motor_readback.py")
generator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(generator)


class PrivateSourceTests(unittest.TestCase):
    def test_public_index_covers_every_original_but_does_not_claim_file_verification(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            index, verified = generator.source_digests(root)
            self.assertEqual(len(index), 25)
            self.assertEqual(sum(key.endswith(".png") for key in index), 24)
            self.assertEqual(sum(key.endswith(".jpg") for key in index), 1)
            self.assertEqual(verified, 0)
            with self.assertRaises(ValueError):
                generator.source_digests(root, require_originals=True)

    def test_partial_or_changed_local_archive_must_not_fall_back_to_manifest(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            index, _ = generator.source_digests(root)
            first = root / next(iter(index))
            first.parent.mkdir(parents=True)
            with self.assertRaisesRegex(ValueError, "Missing original"):
                generator.source_digests(root)
            first.write_bytes(b"wrong bytes")
            with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
                generator.source_digests(root)

    def test_swapping_a_valid_source_across_hips_is_rejected(self):
        record = generator.load_record(generator.DEFAULT_INPUT)
        record["hips"][0]["source_image"] = record["hips"][1]["source_image"]
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "record.json"
            p.write_text(json.dumps(record), encoding="utf-8")
            with self.assertRaises(ValueError):
                generator.load_record(p)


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
        self.assertEqual([m["speed_limit_raw"] for m in self.record["hips"]], ["600", "143.724", "140.172", "145.053"])

    def test_unknown_values_not_filled_with_defaults(self):
        shared = self.record["shared_ui_readback"]
        for field in ("kp_max_raw", "kd_max_raw", "ki_current_raw", "ki_velocity_raw", "fbw_raw"):
            self.assertIsNone(shared[field])
        self.assertEqual(shared["kt_out_raw"], "0")
        self.assertEqual(shared["can_timeout_raw"], 0)
        self.assertEqual([m["observed_can_bitrate_bps"] for m in self.record["hips"]], [1000000, None, None, None])

    def test_per_motor_versions_and_configured_rate_separate_from_detection(self):
        self.assertEqual(self.record["schema_version"],2)
        motors=self.record["hips"]
        self.assertEqual([m["firmware_revision"] for m in motors],["6.4.1.5","3.4.0.4","3.4.0.4","3.4.0.4"])
        self.assertEqual([m["bootloader_revision"] for m in motors],["3.0.0.2","1.0.0.1","1.0.0.1","1.0.0.1"])
        self.assertEqual([m["reported_configured_can_bitrate_bps"] for m in motors],[1000000]*4)
        self.assertEqual([m["can_baud_dropdown"] for m in motors],["1M","1M","1M","1M"])
        lb=motors[3]
        self.assertIsNone(lb["observed_can_bitrate_bps"])
        self.assertFalse(lb["parameter_change_reports"][0]["readback_verified"])
        self.assertFalse(lb["parameter_change_reports"][0]["power_cycle_persistence_verified"])
        self.assertFalse(self.record["baud_identification_note"]["hypothesis_verified"])
        self.assertTrue(all("parameter_change_reports" not in m for m in motors[:3]))
        record=copy.deepcopy(self.record)
        record["hips"][3]["reported_configured_can_bitrate_bps"]=0
        with self.assertRaises(ValueError):
            self.validate_mutated(record)

    def test_new_screenshots_keep_original_sources_and_readings(self):
        motors=self.record["hips"]
        self.assertEqual([m["previous_readbacks"][0]["speed_limit_raw"] for m in motors],["600","144.322","140.54","145.61"])
        self.assertEqual(motors[3]["previous_readbacks"][0]["speed_limit_raw"],"145.61")
        self.assertEqual(motors[0]["previous_readbacks"][0]["source_image"]["file"],".assets/wheel_leg_dm8009/Lf.png")
        self.assertEqual(motors[3]["previous_readbacks"][0]["source_image"]["file"],".assets/wheel_leg_dm8009/Lb.png")
        self.assertIsNone(motors[0]["previous_readbacks"][0]["firmware_revision"])
        record=copy.deepcopy(self.record)
        record["hips"][3]["previous_readbacks"][0]["source_image"]["sha256"]="0"*64
        with self.assertRaises(ValueError):
            self.validate_mutated(record)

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
