"""用内存探针和临时文件复现已读数据丢失，不接硬件，也不发送控制帧。"""

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from .test_sentry_pitch_capture import MemoryProbe, SIM_INFO, Simulated, capture, dual_down_ready, saved_row, seal
else:
    from test_sentry_pitch_capture import MemoryProbe, SIM_INFO, Simulated, capture, dual_down_ready, saved_row, seal


class PitchJournalTest(unittest.TestCase):
    """探针收到的原始行、成功解码的行和检查结论各自核对。"""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dest = Path(tmp.name) / "run"

    def read(self, name):
        """独立打开日志，避免把尚未写出的内存内容当成文件证据。"""
        return [json.loads(line) for line in (self.dest / (name + ".jsonl")).read_bytes().splitlines()]

    def replay(self, change=None, **options):
        sim = Simulated(change)
        return capture.collect(self.dest, sim, SIM_INFO["build_id"], elf_sha=SIM_INFO["sha256"],
                               notify=lambda _: None, pause=lambda _: None, clock=sim.clock, **options)

    def test_whole_block_saved_before_state_check_or_decode(self):
        # 第一次取 73，第二次一条探针指令同时返回 74、75、76。
        for case, samples in (("ready", 2), ("alarm", 1), ("torn", 1), ("unknown", 1)):
            self.dest = self.dest.with_name(case)
            before_postcheck = []
            received = []

            class Probe(MemoryProbe):
                def slot(self, seq):
                    raw = super().slot(seq)
                    if seq == 74:
                        if case == "ready":
                            dual_down_ready(raw)
                        elif case == "alarm":
                            raw[29] = 4
                            seal(raw)
                        elif case == "torn":
                            raw[-1] += 1  # 首尾不一致，也得保留探针原样送回的 36 个字。
                        else:
                            self.state = "unknown"
                    received.append(raw)
                    return raw

                def sendall(probe, data):
                    # 下一次检查核状态前，另一个文件句柄必须能看到整块，包括尚未解码的两行。
                    if data.strip() == b"targets" and len(received) == 4:
                        before_postcheck.extend(self.read("raw"))
                    super().sendall(data)

            dev = Probe()
            dev.newest = 73

            def next_batch(_):
                self.assertEqual(dev.newest, 73)  # 出错后不得再索取下一批。
                dev.newest = 76

            with self.subTest(case=case), patch("socket.create_connection", return_value=dev) as opened:
                with capture.Channel(SIM_INFO) as ch, self.assertRaises((capture.Stop, capture.live.ProbeIOError)):
                    capture.collect(self.dest, ch, SIM_INFO["build_id"], pause=next_batch, notify=lambda _: None)
                self.assertEqual(opened.call_count, 1)
                self.assertTrue(dev.closed)
                self.assertEqual([row["raw"] for row in before_postcheck], received)
                self.assertEqual([row["raw"][0] for row in self.read("raw")], [73, 74, 75, 76])
                self.assertEqual(len(self.read("samples")), samples)
                report = capture.check_raw(self.dest)
                self.assertEqual((report["raw_rows"], report["raw_only_rows"]), (4, 4 - samples))
                self.assertEqual(report["invalid_rows"], int(case == "torn"))
                self.assertEqual(report["source_outcome"], "failed")
                self.assertTrue(report["sealed"] and report["diagnostic_only"])
                with self.assertRaises(capture.Stop):
                    capture.audit(self.dest)

    def test_ready_changes_do_not_cut_short_independent_recording(self):
        # 120 秒内反复取得、丢失准备资格，始终没有输入和输出。
        result = self.replay(lambda i, w: dual_down_ready(w) if i % 2 else w, record_only=True)
        self.assertEqual((result["elapsed_ms"], result["raw_rows"], result["sample_rows"]), (120000, 6001, 6001))
        self.assertEqual((result["safe_rows"], result["ready_rows"]), (3001, 3000))
        self.assertEqual(result["outcome"], "recorded_only")
        self.assertEqual(capture.check_raw(self.dest)["raw_only_rows"], 0)
        with self.assertRaises(capture.Stop):
            capture.previous_idle(self.dest, SIM_INFO)

    def test_diagnostic_cannot_replace_safe_even_when_every_row_is_safe(self):
        with patch.object(capture, "WINDOW_MS", 80):
            self.replay(record_only=True)
        with self.assertRaisesRegex(capture.Stop, "--check-raw"):
            capture.previous_idle(self.dest, SIM_INFO)
        for extra in (dict(passive=True), dict(prior={}), dict(standby=True), dict(unloaded=True)):
            with self.subTest(extra=extra), self.assertRaises(capture.Stop):
                capture.Timeline(**{"passive": False, **extra}, record_only=True)

    def test_real_permission_or_new_input_stops_after_saving_the_row(self):
        for key in ("motion", "rx", "alarm"):
            self.dest = self.dest.with_name(key)
            with self.subTest(key=key), self.assertRaises(capture.Stop):
                self.replay(lambda i, w: saved_row(w[0], w[1], **{key: 1}) if i == 2 else w, record_only=True)
            self.assertEqual([row["raw"][0] for row in self.read("raw")], [77, 78, 79])
            self.assertEqual(capture.check_raw(self.dest)["source_outcome"], "failed")

    def test_interrupt_keeps_complete_lines_without_a_summary(self):
        def interrupt(i, raw):
            if i == 3:
                raise KeyboardInterrupt()
            return raw

        with self.assertRaises(KeyboardInterrupt):
            self.replay(interrupt)
        self.assertEqual(capture.check_raw(self.dest)["raw_rows"], 3)
        # 模拟进程被直接结束：没有汇总，最后一行尚未写完整，不能补成一行。
        (self.dest / "summary.json").unlink()
        with (self.dest / "raw.jsonl").open("ab") as stream:
            stream.write(b'{"idx":4,"raw":[')
        argv = ["capture", "--check-raw", str(self.dest)]
        with patch.object(sys, "argv", argv), patch("sys.stdout", new_callable=io.StringIO) as out, \
                patch.object(capture, "installed", side_effect=AssertionError("离线复核不得访问设备")):
            capture.main()
            report = json.loads(out.getvalue())
        self.assertEqual(report["raw_rows"], 3)
        self.assertTrue(report["truncated_tail"] and report["diagnostic_only"])
        self.assertFalse(report["sealed"])
        self.assertIsNone(report["source_outcome"])

    def test_record_only_cli_reads_ready_without_a_previous_session(self):
        dev = MemoryProbe()
        dev.slot = lambda seq: dual_down_ready(saved_row(seq, 1000))
        # 缩短模拟窗口到一行，真实 120 秒时长由交替状态测试覆盖。
        with patch.object(capture, "ROOT", self.dest), patch.object(capture, "WINDOW_MS", 0), \
                patch.object(capture, "installed", return_value=SIM_INFO), \
                patch.object(sys, "argv", ["capture", "--record-only"]), \
                patch("sys.stdout", new_callable=io.StringIO) as out, \
                patch("socket.create_connection", return_value=dev) as opened:
            capture.main()
        self.assertEqual(opened.call_count, 1)
        self.assertTrue(dev.closed)
        self.assertIn("recorded_only", out.getvalue())
        folder, = (self.dest / "build" / "sentry-pitch").iterdir()
        self.assertEqual(capture.check_raw(folder)["raw_rows"], 1)
        self.assertTrue(all(cmd == "targets" or cmd.startswith("mdw ") for cmd in dev.commands))

    def test_failed_sample_write_leaves_the_original_row(self):
        # 只让派生文件写入失败，检查原始行确实已经刷新到了单独的文件。
        def fail_sample_write(stream, record):
            if Path(stream.name).name == "samples.jsonl":
                raise OSError("sample write failed")
            return write_line(stream, record)

        write_line = capture._line
        with patch.object(capture, "_line", side_effect=fail_sample_write), self.assertRaisesRegex(OSError, "sample"):
            self.replay()
        report = capture.check_raw(self.dest)
        self.assertEqual((report["raw_rows"], report["sample_rows"], report["raw_only_rows"]), (1, 0, 1))
        self.assertEqual(report["source_outcome"], "failed")

    def test_gap_survives_without_samples_and_cannot_be_a_success(self):
        def skip(i, raw):
            if i == 2:
                raw[0] = raw[-1] = raw[0] + 1  # 行内校验仍通过，序号中间少了一拍。
            return seal(raw)

        with self.assertRaises(capture.Stop):
            self.replay(skip, record_only=True)
        (self.dest / "samples.jsonl").unlink()
        report = capture.check_raw(self.dest)
        self.assertEqual((report["raw_rows"], report["sequence_breaks"], report["invalid_rows"]), (3, 1, 0))
        self.assertIsNone(report["sample_rows"])
        self.assertIsNone(report["raw_only_rows"])
        self.assertEqual(report["source_outcome"], "failed")

    def test_bad_address_or_incomplete_reply_is_not_a_complete_block(self):
        # 探针回包少字或地址不连续时，不能把部分内存当成正常回包写进原始文件。
        for condition in ("wrong_address", "partial"):
            self.dest = self.dest.with_name(condition)
            dev = MemoryProbe()
            setattr(dev, condition, True)
            with self.subTest(condition=condition), patch("socket.create_connection", return_value=dev) as connect:
                with capture.Channel(SIM_INFO) as ch, self.assertRaises(capture.live.ProbeIOError):
                    capture.collect(self.dest, ch, SIM_INFO["build_id"], record_only=True, notify=lambda _: None)
                self.assertEqual(connect.call_count, 1)
                self.assertEqual(capture.check_raw(self.dest)["raw_rows"], 0)

    def test_raw_missing_or_truncated_cannot_be_a_legacy_recording(self):
        with patch.object(capture, "WINDOW_MS", 80):
            self.replay()
        path = self.dest / "raw.jsonl"
        path.write_bytes(path.read_bytes()[:-10])
        with self.assertRaises(capture.Stop):
            capture.check_raw(self.dest)
        path.unlink()
        with self.assertRaisesRegex(capture.Stop, "raw"):
            capture.audit(self.dest)

    def test_journal_must_match_both_hash_and_decoded_file(self):
        with patch.object(capture, "WINDOW_MS", 80):
            self.replay()
        path = self.dest / "raw.jsonl"
        rows = self.read("raw")
        rows[1]["span_ns"][0] += 1
        path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf8")
        with self.assertRaisesRegex(capture.Stop, "raw"):
            capture.check_raw(self.dest)
        with self.assertRaisesRegex(capture.Stop, "raw"):
            capture.audit(self.dest)
        # 即使给原始文件重算散列，逐行核对仍应发现它与解码文件不再对应。
        summary = self.dest / "summary.json"
        data = json.loads(summary.read_bytes())
        data["raw_sha256"] = capture.digest(path)
        summary.write_text(json.dumps(data), encoding="utf8")
        with self.assertRaisesRegex(capture.Stop, "原始"):
            capture.audit(self.dest)


if __name__ == "__main__":
    unittest.main()
