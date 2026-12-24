"""单段对齐只用内存模拟的四髋记录，不连接串口，也不修改车辆参数。"""
import contextlib
import csv
import importlib.util
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import hip_directions as directions

EVIDENCE = ROOT / "docs/workflow/tickets/MC02-0178-hip-capture-evidence"
SPEC = importlib.util.spec_from_file_location("direction_fixture", EVIDENCE / "replay.py")
replay = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(replay)


class DirectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        """每段都有四路静止反馈，但现场只标记其中一根杆；不同片段不必同时对齐四根杆。"""
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.root = Path(tmp.name)
        initial = {name: 0.0 for name in replay.PLANTED}
        for name, degrees in (("a", 0), ("b", -30), ("c", -15), ("d", 30), ("e", 15), ("f", 45),
                              ("back", .3), ("bad", 5), ("flat", 90), ("up", 180), ("tiny", 3)):
            values = {key: math.radians(degrees) for key in initial}
            replay.mock_capture(cls.root / name, values, initial)
        replay.mock_capture(cls.root / "only_rb", {**initial, "RB": math.radians(-30)}, initial)
        replay.mock_capture(cls.root / "same_bytes", initial, initial)

    def read(self, *poses, label="RB", **overrides):
        opts = dict(axis_confirmed=True, body_confirmed=True, synced=True, continuous=True)
        return directions.assess(self.root, label, poses, **{**opts, **overrides})

    def test_raw_down_is_not_a_zero_calibration(self):
        out = self.read("a=下")
        self.assertEqual((out["label"], out["configured_id"], out["segment"]), ("RB", 3, "大腿（右）"))
        self.assertEqual(out["origin"], "synthetic_replay")
        self.assertEqual(out["readings"][0]["p_code"], replay.code(-2.91))
        self.assertIsNone(out["candidate"])
        self.assertIsNone(out["tentative_sign"])
        self.assertFalse(out["motor_output_authorized"])

    def test_each_external_confirmation_is_required(self):
        for key in ("axis_confirmed", "body_confirmed", "synced", "continuous"):
            out = self.read("a=下", "b=后30", "c=后15", **{key: False})
            self.assertIn(key, out["missing_confirmations"])
            self.assertIsNone(out["tentative_sign"])
            self.assertIsNone(out["candidate"])

    def test_can_compare_same_fixture_before_claiming_continuity(self):
        # 相同安装姿态是否跳变，必须在勾选跨次连续之前就能从两组协议原码中看出来。
        out = directions.assess(self.root, "RB", ("a=下", "bad=下"))
        self.assertGreater(out["repeat_delta_codes"], 200)
        self.assertIsNone(out["return_error_deg"])
        self.assertIsNone(out["candidate"])
        self.assertIsNone(out["tentative_sign"])

    def test_near_half_turn_cannot_be_used_as_independent_direction(self):
        with self.assertRaisesRegex(ValueError, "opposite_or_reset"):
            self.read("a=下", "b=后30", "c=上")

    def test_unconfirmed_geometry_returns_only_raw_references(self):
        result = directions.assess(self.root, "RB", ("a=下", "b=后30", "c=后15"))
        self.assertIsNone(result["candidate"])
        self.assertEqual(len(result["readings"]), 3)
        self.assertEqual(len(result["missing_confirmations"]), 4)
        self.assertIs(result["motor_output_authorized"], False)

    def test_common_body_reference_error_can_survive_all_three_checks(self):
        # 故意让三次标注都偏 5°。程序可以判断相对变化，但单靠编码器发现不了这个共同误差。
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            initial = {key: 0.0 for key in replay.PLANTED}
            for name, given in (("a", 0), ("b", 30), ("c", 15)):
                replay.mock_capture(root / name, {**initial, "RB": math.radians(given+5)}, initial)
            result = directions.assess(root, "RB", ("a=下", "b=前30", "c=前15"),
                                       axis_confirmed=True, synced=True, body_confirmed=True, continuous=True)
            f = result["candidate"]
            self.assertAlmostEqual(math.degrees(f["intercept_rad"] - replay.PLANTED["RB"][1]), -5, delta=.02)
            self.assertLess(abs(math.degrees(f["holdout_error_rad"])), .03)
            self.assertFalse(result["motor_output_authorized"])

    def test_short_or_empty_recording_is_not_a_corrupt_archive(self):
        # 重放首轮的 1+3 字节及空白对照。原件一致仍不能定零；只改计数则属于文件不一致。
        for chunks, problem in (([b"\xfe", b"\xfc\xfc\xfe"], "serial_stream:tail_bytes=4"),
                                ([b""], "no_serial_bytes")):
            with self.subTest(problem=problem), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp) / "sample"
                folder.mkdir()
                ticks = iter([0, 0, 107_556_000, 107_556_000, 107_724_000, 1_000_000_000, 1_001_000_000])
                data = iter(chunks)
                with contextlib.redirect_stdout(io.StringIO()):
                    summary = replay.listen.collect(lambda: next(data, b""), folder, 1, 100_000, "MEMORY_ONLY",
                                                    clock=lambda: next(ticks))
                self.assertFalse(summary["candidate_static_window"])
                self.assertIsNone(summary["hips"]["RB"]["p_rad"])
                with self.assertRaisesRegex(ValueError, problem):
                    directions.assess(tmp, "RB", ("sample=下",))
                metadata = folder / "capture.json"
                changed = json.loads(metadata.read_text(encoding="utf-8"))
                changed["parser_issues"] = {"tail_bytes": 3}
                metadata.write_text(json.dumps(changed), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "capture_mismatch"):
                    directions.assess(tmp, "RB", ("sample=下",))

    def test_reject_missing_peer_even_for_one_marked_segment(self):
        # 单段只放宽需要量角的杆数，不放宽接收窗口。没有其余三台的有效记录时不能误报四路正常。
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            folder = Path(tmp) / "rb"
            folder.mkdir()
            raw = folder / "frames.csv"
            with raw.open("x", encoding="utf-8", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(replay.rx.FIELDS)
                for frame in replay.rx.read_csv(self.root / "a" / "frames.csv"):
                    if frame.can_id == 3:
                        writer.writerow(frame.row())
            replay.rx.write_report(raw, folder, 1_000_000, 60_000, "csv_replay")
            with self.assertRaisesRegex(ValueError, "not_static_window"):
                directions.assess(tmp, "RB", ("rb=下",))

    def test_direction_only_and_return_are_not_a_holdout(self):
        result = self.read("a=下", "only_rb=后偏", "back=下")
        self.assertEqual(result["tentative_sign"], 1)
        self.assertIsNone(result["readings"][1]["q_deg"])
        self.assertLess(result["return_error_deg"], .35)
        self.assertIsNone(result["candidate"])
        self.assertFalse(result["motor_output_authorized"])
        with self.assertRaisesRegex(ValueError, "insufficient_travel"):
            self.read("a=下", "only_rb=后偏", label="RF")

    def test_known_body_directions_and_ids(self):
        for label, motor in (("RB", 3), ("LB", 4), ("RF", 2), ("LF", 1)):
            for pair in (("b=后30", "c=后15"), ("d=前30", "e=前15"), ("flat=前平", "f=前45")):
                r = self.read("a=下", *pair, label=label)
                candidate = r["candidate"]
                sign, bias = replay.PLANTED[label]
                self.assertEqual(r["configured_id"], motor)
                self.assertFalse(r["motor_output_authorized"])
                self.assertEqual(candidate["sign"], sign)
                self.assertLess(abs(directions.cal.wrap(candidate["intercept_rad"]-bias)), 12.5/65535)
                self.assertLess(abs(candidate["holdout_error_rad"]), 25/65535)

    def test_angle_pair_does_not_publish_without_another_direction(self):
        for series in (("a=下", "b=后30"), ("a=下", "d=前偏"), ("a=下", "back=下", "d=前30")):
            out = self.read(*series)
            self.assertEqual(out["tentative_sign"], 1)
            self.assertIsNone(out["candidate"])

    def test_repeatability_and_three_distinct_angles_can_coexist(self):
        only = self.read("a=下", "back=下")
        self.assertIsNotNone(only["return_error_deg"])
        self.assertIsNone(only["candidate"])
        out = self.read("a=下", "back=下", "b=后30", "c=后15")
        self.assertEqual(out["candidate"]["sign"], 1)
        # 不强求到达竖直位置。三个可达且有依据的基准方向也可以拟合。
        self.assertIsNotNone(self.read("e=前15", "f=前45", "d=前30")["candidate"])

    def test_reject_reset_small_change_opposite_or_wrong_projection(self):
        cases = [
            (("a=下", "only_rb=后偏", "bad=下"), "reference_shift"),
            (("a=下", "tiny=前偏"), "insufficient_travel"),
            (("a=下", "up=上"), "opposite_or_reset"),
            (("a=下", "b=后30", "e=后15"), "holdout_error"),
            (("a=下", "b=后45"), "unexpected_gain"),
            (("e=前15", "b=后偏"), "tilt_requires_down"),
            (("a=下", "flat=前偏"), "tilt_not_oblique"),
            (("a=下", "b=后偏", "c=后15"), "mixed_reference_types"),
        ]
        for series, why in cases:
            with self.subTest(series=series), self.assertRaisesRegex(ValueError, why):
                self.read(*series)

    def test_reject_missing_ambiguous_and_reused_data(self):
        for series in ((), ("a=前垂直",), ("a=下", "a=下"), ("a=下", "same_bytes=下"),
                       ("../a=下",), ("a=前偏",), ("a=下", "d=前30", "b=后30", "c=后15")):
            with self.subTest(series=series), self.assertRaises(ValueError):
                self.read(*series)
        with self.assertRaises(ValueError):
            self.read("a=下", label="RW")
