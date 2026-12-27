"""只用内存里的读数检查 pitch 记录器，不连接探针或生成控制帧。"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/sentry_vision"))

from sentry_pitch_observer import TrialStopped, record_window


def sample(second, **changes):
    """模拟一行已经读到的诊断量，默认是停机状态。"""
    stamp = 500_000_000_000 + round(second * 1e9)
    tick = 1000 + round(second * 1e3)
    data = dict(tick=tick, end=tick + 2, rx=8, rx_mode=0, mode=0, fault=0,
                shoot=0, loader=0, motion=0, on=0, func=0, vis=0, torque=0,
                angle=0, goal=0)
    data.update(changes)
    return {"sample": tick}, data, {"angle_rate": [stamp - 1, stamp + 1]}


class PitchObserverTest(unittest.TestCase):
    """用跳变时钟检查终点，测试不用实际等待两分钟。"""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)
        self.messages = []
        self.startup = [sample(i) for i in range(5)]

    def capture(self, rows):
        return record_window(self.path, iter(rows).__next__, initial_tick=990, initial_rx=8,
                             notify=self.messages.append)

    def lines(self, name="samples"):
        text = (self.path / (name + ".jsonl")).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]

    def summary(self):
        return json.loads((self.path / "summary.json").read_bytes())

    def test_full_window_includes_release_and_idle(self):
        rows = self.startup + [sample(12, on=1), sample(13), sample(119.9), sample(120)]
        info = self.capture(rows)
        self.assertEqual(info["active"], 1)
        self.assertEqual(info["rows"], len(rows))
        self.assertEqual(info["elapsed"], 120)
        self.assertIsNone(info["stop_row"])
        self.assertEqual(self.summary()["result"], "recorded")
        self.assertEqual(self.summary(), json.loads((self.path / "live.json").read_bytes()))

    def test_alarm_precedes_next_read_and_cannot_clear(self):
        def readings():
            yield from self.startup
            yield sample(34.513, rx=14, rx_mode=2, on=1, mode=0, vis=0)
            # 下一次读取之前，控制台已经告警，事件和对应原始数据已落盘。
            self.assertIn("STOP_TRIAL", self.messages[-1])
            self.assertEqual(self.lines("events")[0]["row"], 6)
            self.assertEqual(self.lines()[-1]["d"]["rx_mode"], 2)
            yield sample(35, rx=15, rx_mode=2, mode=2, vis=1, on=1, angle=21)
            yield sample(36, rx=16, angle=26.7)
            yield sample(120, rx=16, angle=1)

        with self.assertRaises(TrialStopped):
            self.capture(readings())
        info = self.summary()
        self.assertEqual((info["stop_row"], info["tail_rows"]), (6, 3))
        self.assertEqual(info["result"], "trial_stopped")
        self.assertEqual(self.lines()[7]["phase"], "after_stop")
        self.assertEqual(self.lines()[7]["d"]["angle"], 26.7)
        self.assertEqual(sum("STOP_TRIAL" in s for s in self.messages), 1)
        index = next(i for i, s in enumerate(self.messages) if "STOP_TRIAL" in s)
        self.assertFalse(any("READY" in s or "STATUS" in s for s in self.messages[index:]))

    def test_late_selected_request_extends_once_only(self):
        rows = self.startup + [sample(119.8, mode=2), sample(120), sample(124.7, mode=2),
                               sample(124.8), sample(128)]
        with self.assertRaises(TrialStopped):
            self.capture(rows)
        self.assertEqual(self.summary()["elapsed"], 124.8)
        self.assertEqual(self.summary()["tail_rows"], 3)

    def test_old_cache_does_not_implicate_new_session(self):
        self.assertIsNone(self.capture(self.startup + [sample(120, rx_mode=2)])["stop_row"])

    def test_frame_count_change_during_read_is_flagged(self):
        rows = self.startup + [sample(5, rx_mode=2, rx_after=9), sample(120)]
        with self.assertRaises(TrialStopped):
            self.capture(rows)
        self.assertEqual(self.summary()["stop_row"], 6)
        self.assertTrue(self.lines()[5]["rx_changed_during_read"])

    def test_precheck_never_enters_measurement_on_a_request(self):
        with self.assertRaises(TrialStopped):
            self.capture([sample(0, rx=9, rx_mode=2), sample(120)])
        self.assertEqual(self.summary()["result"], "aborted")
        self.assertEqual(self.summary()["rows"], 1)
        self.assertFalse(any("READY" in s for s in self.messages))

    def test_probe_failure_after_alarm_is_not_retried(self):
        def readings():
            yield from self.startup
            yield sample(7, rx=9, rx_mode=2)
            raise TimeoutError("unknown")

        with self.assertRaisesRegex(TimeoutError, "unknown"):
            self.capture(readings())
        self.assertEqual(self.summary()["result"], "aborted")
        self.assertEqual(self.summary()["stop_row"], 6)
        self.assertEqual(len(self.lines()), 6)
        self.assertEqual(self.lines("events")[-1]["event"], "abort")

    def test_hard_stop_wins_even_during_tail(self):
        for change in (dict(fault=1), dict(loader=1), dict(shoot=1), dict(torque=3.7),
                       dict(motion=3), dict(tick=5), dict(end=1)):
            with self.subTest(change=change), tempfile.TemporaryDirectory() as folder:
                self.path = Path(folder)
                with self.assertRaises(TrialStopped):
                    self.capture(self.startup + [sample(8, mode=2), sample(10, **change), sample(120)])
                self.assertEqual(self.summary()["result"], "aborted")
                self.assertEqual(len(self.lines()), 7)

    def test_active_endpoint_is_not_success(self):
        with self.assertRaises(TrialStopped):
            self.capture(self.startup + [sample(120, func=3, on=1)])
        self.assertEqual(self.summary()["result"], "aborted")

    def test_alarm_at_end_never_restarts_full_window(self):
        rows = self.startup + [sample(120, mode=2), sample(124.9), sample(125), sample(126)]
        with self.assertRaises(TrialStopped):
            self.capture(rows)
        self.assertEqual(self.summary()["deadline_s"], 125)
        self.assertEqual(self.summary()["rows"], 8)

    def test_keyboard_interrupt_saves_last_good_sample(self):
        def readings():
            yield from self.startup
            raise KeyboardInterrupt()

        with self.assertRaises(KeyboardInterrupt):
            self.capture(readings())
        self.assertEqual(self.summary()["result"], "aborted")
        self.assertEqual(self.summary()["rows"], 5)

    def test_bad_host_timestamp_preserves_earlier_rows(self):
        with self.assertRaises(TrialStopped):
            self.capture(self.startup + [sample(4), sample(130)])
        self.assertEqual(len(self.lines()), 5)
        self.assertEqual(self.summary()["result"], "aborted")

    def test_same_folder_does_not_overwrite(self):
        self.capture(self.startup + [sample(120)])
        saved = (self.path / "samples.jsonl").read_bytes()
        with self.assertRaises(FileExistsError):
            self.capture(self.startup)
        self.assertEqual(saved, (self.path / "samples.jsonl").read_bytes())


if __name__ == "__main__":
    unittest.main()
