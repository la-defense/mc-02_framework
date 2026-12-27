"""离线拼接测试。只生成简化的日志文字和诊断行，不构造或下发串口帧。"""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from .test_sentry_pitch_capture import Simulated, capture, saved_row, seal
else:
    from test_sentry_pitch_capture import Simulated, capture, saved_row, seal
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools/sentry_vision"))
import sentry_pitch_pairs as pairs


def line(ms, mode, pitch, crc):
    """时间原点故意与 MCU 无关。CRC 是手工标签，不是有效的串口数据。"""
    return (f"[2026-01-01 03:04:05.{ms:03d}] [file] [info] [Gimbal][TX] "
            f"head=SP mode={mode} pitch={pitch} crc16=0x{crc:04X}\n")


def sample(i, w):
    """第 51、55、56 次采样观察到新输入：同一角度重复两次，然后释放。"""
    if i < 51:
        return w
    if i == 56:
        w[30:34] = [9, 0x3F800000, 0x3F800000, 0x3F800000]
    if i <= 55:
        n = 1 if i < 55 else 2
        w = saved_row(w[0], w[1], rx=n, motion=True)
        w[4] = 2018 if n == 1 else 2098
        if i >= 54 and n == 1:
            # 缓存可以仍在，过时后不能再选。使用已经没有缓存的静止反馈。
            w = saved_row(w[0], w[1], rx=n)
            w[30:34] = [9, 0x3F800000, 0x3F800000, 0x3F800000]
            return seal(w)
        w[30] = 10 if 51 < i < 54 else 1
        w[7] |= 4 | 8 | 16 | 32 | (1 << 17) | (1 << 23) | (1 << 24)
        w[8] |= (1 << 16) | 0xD111
        w[12] = w[13]
    else:
        w[3] = 3
        if i == 56:
            w[4] = 2119
            w[7] |= 4 | 8
            w[8] |= 0xD222
    return seal(w)


class PairTest(unittest.TestCase):
    """不能用最近时间戳替代帧计数，也不能把释放解释为水平。"""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "capture"
        self.log = Path(tmp.name) / "input.log"
        self.input = (line(1, 1, 0.05235988, 0xD111) + line(81, 1, 0.05235988, 0xD111)
                      + line(102, 0, 0.0, 0xD222))
        self.log.write_text(self.input, encoding="utf8")
        self.output = Path(tmp.name) / "aligned"
        limit = patch.object(capture, "WINDOW_MS", 1280)
        limit.start()
        self.addCleanup(limit.stop)
        sim = Simulated(sample)
        capture.collect(self.folder, sim, "a" * 40, passive=True, notify=lambda _: None,
                        clock=sim.clock, pause=lambda _: None)

    def test_full_ordered_log(self):
        with patch("socket.create_connection") as connection:
            summary = pairs.match(self.folder, self.log, self.output)
            connection.assert_not_called()
        self.assertEqual(summary["matched"], 3)
        self.assertEqual(summary["updated_inputs"], 2)
        self.assertEqual(summary["first_update_ms"], [2, 2])
        import csv
        with (self.output / "pitch.csv").open(encoding="utf-8-sig") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 65)
        self.assertEqual(rows[51]["tx_line"], "1")
        self.assertEqual(rows[55]["tx_line"], "2")
        self.assertEqual(rows[56]["tx_line"], "3")
        self.assertEqual(rows[56]["request_deg"], "")
        self.assertEqual(rows[51]["goal_deg"], "-3.0")
        self.assertEqual(rows[54]["tx_line"], "")
        self.assertEqual(rows[51]["age_ms"], "2")
        with self.assertRaises(FileExistsError):
            pairs.match(self.folder, self.log, self.output)

    def test_wrong_log_never_produces_a_curve(self):
        for text in (self.input[1:], self.input.split("\n", 1)[1], self.input + self.input,
                     self.input.replace("D111", "D222", 1), self.input.replace("mode=1", "mode=2", 1),
                     self.input.replace("pitch=0.05", "pitch=-0.05"), self.input.replace(".081", ".000"),
                     self.input.replace("pitch=0.05235988", "pitch=nan"), self.input.replace("mode=0", "mode=1"),
                     self.input.replace(" crc16=", " crc16=0xFFFF crc16=")):
            with self.subTest(text=text[:50]), self.assertRaises(capture.Stop):
                self.log.write_text(text, encoding="utf8")
                pairs.match(self.folder, self.log, self.output)
            self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
