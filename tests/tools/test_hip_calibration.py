"""只在临时目录里造四髋原码。三姿态空表和正式电机参数均为只读输入。"""
import csv
import importlib.util
import json
import math
from pathlib import Path
import random
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import hip_calibration as cal

TICKETS = ROOT / "docs/workflow/tickets"
SPEC = importlib.util.spec_from_file_location("hip_replay", TICKETS / "MC02-0178-hip-capture-evidence/replay.py")
replay = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(replay)


class FitTests(unittest.TestCase):
    def test_angle_ruler_and_body_offsets(self):
        self.assertAlmostEqual(cal.angle_from_offsets(105, 105*math.sqrt(3), 210), math.pi/6)
        self.assertAlmostEqual(cal.angle_from_offsets(-125, 125*math.sqrt(3), 250), -math.pi/6)
        self.assertAlmostEqual(cal.angle_from_offsets(0, -250, 250), math.pi)
        for bad in ((0, 0, 210), (0, 250, 210), (math.nan, 5, 250), (2, 1, -3)):
            with self.assertRaises(ValueError):
                cal.angle_from_offsets(*bad)

    def test_angle_branch_cut_and_offset_mean(self):
        # 两个偏置恰好夹住 ±π。普通平均会得到 0，并把 C 的方向反过来。
        points = [(-0.30, math.pi-.301), (0.30, -math.pi+.301), (0.0, math.pi)]
        r = cal.fit(points)
        self.assertEqual(r["sign"], 1)
        self.assertAlmostEqual(abs(r["intercept_rad"]), math.pi)
        self.assertAlmostEqual(r["holdout_error_rad"], 0)

    def test_reject_too_small_ratio_wrong_wrap_or_nonindependent_c(self):
        bad = {"insufficient_travel": [(0, 0), (0.1, 0.1), (.3, .3)],
               "unexpected_gain": [(0, 0), (2.7, .3), (1.8, .2)],
               "ab_mismatch": [(0, 0), (.9, .96), (.4, .4)],
               "p_wrap_or_reset": [(-12.4, 0), (12.4, .6), (12.1, .3)],
               "holdout_not_independent": [(0, 0), (.6, .6), (.59, .59)],
               "holdout_error": [(0, 0), (.6, .6), (.3, -.3)],
               "not_finite": [(0, 0), (.6, math.nan), (.3, .3)],
               "q_not_principal_rad": [(0, 0), (.6, 36), (.3, 18)]}
        for reason, points in bad.items():
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError, reason):
                cal.fit(points)

    def test_quantized_random_angles_with_both_signs(self):
        rng = random.Random(174)
        for _ in range(1000):
            sign = rng.choice((-1, 1))
            origin = rng.uniform(-10, 10)
            offset = rng.uniform(-math.pi, math.pi)
            span = rng.choice((-1, 1))*rng.uniform(.4, 1.8)
            angles = (origin, origin+span, origin+span*rng.uniform(.25, .75))
            points = [(replay.code(p)*25/65535-12.5, cal.wrap(sign*p+offset)) for p in angles]
            f = cal.fit(points)
            self.assertEqual(f["sign"], sign)
            self.assertLess(abs(cal.wrap(f["intercept_rad"]-offset)), 12.5/65535)
            self.assertLess(abs(f["holdout_error_rad"]), 25/65535)

    def test_original_video_and_empty_actual_table(self):
        with tempfile.TemporaryDirectory() as tmp:
            summary = replay.run(Path(tmp))
            real = summary["existing_pose_table"]
            self.assertEqual(real["entered_pq"], 0)
            self.assertIsNone(real["candidates"])
            self.assertFalse(real["motor_output_authorized"])
            self.assertEqual(summary["video_driven_virtual_RF"]["virtual_samples"], 69)
            self.assertEqual(summary["four_simulated_channels"]["planted_signs_recovered"], 4)
            ruler = summary["four_simulated_channels"]["ruler_corner_cases"]
            self.assertEqual([entry["accepted"] for entry in ruler], [256, 256, 222])
            for item in ruler:
                self.assertEqual(item["accepted"] + sum(item["rejected"].values()), 256)


class TableTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        q = {pose: {label: angle for label in cal.SEGMENTS} for pose, angle in zip("ABC", (.1, .8, .5))}
        self.table, _ = replay.synthetic_table(self.root, q)
        self.rows = list(cal.read_table(self.table).values())

    def copy_table(self, rows):
        path = self.root / "changed.csv"
        with path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=cal.HEADER)
            writer.writeheader()
            writer.writerows(rows)
        return path

    def test_valid_data_without_captures_is_not_a_calibration(self):
        self.assertIsNone(cal.assess(self.table)["candidates"])
        complete = cal.assess(self.table, self.root)
        self.assertEqual(len(complete["candidates"]), 4)
        self.assertEqual(complete["origin"], "synthetic_replay")
        self.assertFalse(complete["motor_output_authorized"])

    def test_ruler_needs_sync_axis_and_valid_distances(self):
        source = replay.HERE / "ruler-poses.csv"
        target = self.root / "derived.csv"
        for reason, values in (("ruler_basis_not_confirmed", ["10", "210", "10", "250", "fixture", "", "输出轴"]),
                               ("unexpected_length", ["0", "40", "10", "250", "fixture", "是", "输出轴"])):
            with source.open(encoding="utf-8-sig", newline="") as f:
                header, *rows = csv.reader(f)
            bad = self.root / "bad.csv"
            with bad.open("w", encoding="utf-8", newline="") as f:
                w = csv.writer(f)
                w.writerow(header)
                w.writerows([r[:2]+values for r in rows])
            with self.assertRaisesRegex(ValueError, reason):
                cal.make_pose_table(bad, self.root, target)
            self.assertFalse(target.exists())

    def test_ruler_never_replaces_original_table(self):
        angles = {pose: {label: angle for label in cal.SEGMENTS} for pose, angle in zip("ABC", (.1, .8, .5))}
        replay.mock_ruler(self.root, angles)
        before = self.table.read_bytes()
        with self.assertRaises(FileExistsError):
            cal.make_pose_table(self.root / "SYNTHETIC-RULER.csv", self.root, self.table)
        self.assertEqual(self.table.read_bytes(), before)

    def test_mislabelled_missing_or_duplicate_row(self):
        other = self.rows[1]["配置ID"]
        for rows in (self.rows[:-1], self.rows+self.rows[:1], [{**self.rows[0], "配置ID": other}]+self.rows[1:]):
            with self.assertRaises(ValueError):
                cal.assess(self.copy_table(rows), self.root)

    def test_wrong_axis_timestamp_or_bad_input_rejects_whole_group(self):
        for key, value in (("原值单位", "deg"), ("反馈轴端", "转子"), ("同步时刻_us", "0"), ("反馈原值", "0"),
                           ("连续输出轴角p_rad", "1e100"), ("车体系杆角q_rad", ""), ("车体系杆角q_rad", "inf"),
                           ("角度测量依据", " ")):
            rows = [{**self.rows[0], key: value}] + self.rows[1:]
            result = cal.assess(self.copy_table(rows), self.root)
            self.assertIsNone(result["candidates"], key)
            self.assertTrue(result["issues"], key)

    def test_modified_capture_is_rejected(self):
        with (self.root / "B/frames.csv").open("ab") as f:
            f.write(b"\n")
        with self.assertRaisesRegex(ValueError, "source_changed"):
            cal.assess(self.table, self.root)

    def test_csv_only_import_preserves_raw_and_never_becomes_serial(self):
        # 用现有测试包导出的帧表演练从外部 CSV 导入，原件和副本的内容必须相同。
        import contextlib
        import io
        target = self.root / "csv"
        for pose in "ABC":
            (target / pose).mkdir(parents=True)
            raw = self.root / pose / "frames.csv"
            with contextlib.redirect_stdout(io.StringIO()):
                cal.feedback.write_report(raw, target / pose, 1_000_000, 60_000, "csv_replay")
            self.assertEqual(raw.read_bytes(), (target / pose / "frames.csv").read_bytes())
        summary = cal.assess(self.table, target)
        self.assertEqual(summary["origin"], "csv_replay")
        self.assertIsNotNone(summary["candidates"])
        self.assertFalse(summary["motor_output_authorized"])

    def test_csv_matching_digest_does_not_replace_original_bytes(self):
        import hashlib
        folder = self.root / "B"
        raw = folder / "frames.csv"
        # 改 CSV 后同步改它自己的摘要，仍应能从原始串口包发现不相符。
        raw.write_bytes(raw.read_bytes().replace(b"19 1a", b"19 1b", 1))
        path = folder / "summary.json"
        meta = json.loads(path.read_text(encoding="utf-8"))
        meta["raw_sha256"] = hashlib.sha256(raw.read_bytes()).hexdigest()
        path.write_text(json.dumps(meta), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "capture_mismatch"):
            cal.assess(self.table, self.root)

    def test_raw_bytes_time_and_origin_must_agree(self):
        # 不能只检查 frames.csv 而不核对采集时的字节和时间。尤其不能改一行就把模拟当实测。
        folder = self.root / "A"
        for name, replacement in (("serial.bin", b"\0"),
                                  ("chunks.csv", b"rx_us,start_byte,size\n0,0,1\n"),
                                  ("summary.json", (folder / "summary.json").read_bytes().replace(
                                      b"synthetic_replay", b"dm_usb2can_serial_rx"))):
            with self.subTest(name=name):
                path = folder / name
                before = path.read_bytes()
                try:
                    path.write_bytes(replacement)
                    with self.assertRaisesRegex(ValueError, "capture_mismatch"):
                        cal.assess(self.table, self.root)
                finally:
                    path.write_bytes(before)

    def test_changed_stream_quality_is_rejected(self):
        path = self.root / "A/summary.json"
        summary = json.loads(path.read_text(encoding="utf-8"))
        summary["stream_issues"] = ["tail_bytes"]
        path.write_text(json.dumps(summary), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "not_static_window"):
            cal.assess(self.table, self.root)
