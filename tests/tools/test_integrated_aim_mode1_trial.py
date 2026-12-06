"""mode 1 空仓人工脚本离线测试；不打开真实串口。"""

import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import integrated_aim_mode1_trial as trial
from protocol_observer_serial import crc16


def status(pitch: float, mode: int = 1) -> bytes:
    """给脚本构造固定 yaw、指定 pitch 的有效上行帧。"""
    payload = struct.pack("<2sB9fH", b"SP", mode, 1.0, 0.0, 0.0, 0.0,
                          -0.6, 0.0, pitch, 0.0, 30.0, 0)
    return payload + struct.pack("<H", crc16(payload))


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        self.value += 0.005
        return self.value


class FakeLink:
    def __init__(self, initial_pitch: float = 0.68, abort_after: int | None = None):
        self.writes = []
        self.initial_pitch = initial_pitch
        self.abort_after = abort_after

    def read(self, _):
        pitch = max(0.0, self.initial_pitch - len(self.writes) * 0.01)
        mode = 0 if self.abort_after is not None and len(self.writes) >= self.abort_after else 1
        return status(pitch, mode)

    def write(self, frame):
        self.writes.append(frame)
        return len(frame)


class Mode1TrialTest(unittest.TestCase):
    def test_frame_modes_crc_and_zero_velocity(self):
        for mode in (0, 1, 2):
            frame = trial.target_frame(mode, -0.6)
            self.assertEqual(len(frame), 29)
            self.assertEqual(frame[:3], b"SP" + bytes([mode]))
            self.assertEqual(crc16(frame[:27]), struct.unpack_from("<H", frame, 27)[0])
            values = struct.unpack_from("<6f", frame, 3)
            self.assertAlmostEqual(values[0], -0.6)
            self.assertEqual(values[1:], (0.0,) * 5)
        with self.assertRaises(ValueError):
            trial.target_frame(3, -0.6)
        with self.assertRaises(ValueError):
            trial.target_frame(1, math.nan)

    def test_preflight_refuses_non_hardstop_without_writes(self):
        link = FakeLink(initial_pitch=0.1)
        with self.assertRaisesRegex(RuntimeError, "未发送控制帧"):
            trial.run(link, 2.0, clock=FakeClock(), sleep=lambda _: None)
        self.assertEqual(link.writes, [])

    def test_run_lifts_then_mode1_then_mode0(self):
        link = FakeLink()
        trace = []
        result = trial.run(link, 2.0, clock=FakeClock(), sleep=lambda _: None, trace=trace)
        modes = [frame[2] for frame in link.writes]
        self.assertEqual(result["sent_mode"], 1)
        self.assertEqual(len(modes), sum(result["sent_frames"].values()))
        self.assertEqual(set(modes), {0, 1})
        first_one = modes.index(1)
        self.assertGreater(first_one, 0)
        self.assertTrue(all(mode == 0 for mode in modes[:first_one]))
        self.assertTrue(all(mode == 0 for mode in modes[-result["sent_frames"]["mode0"]:]))
        self.assertTrue(all(row[5] == 1 for row in trace))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "nested" / "mode1.csv"
            trial.save_trace(path, trace)
            self.assertEqual(len(path.read_text(encoding="utf-8").splitlines()), len(trace) + 1)

    def test_ready_loss_stops_without_mode1_or_extra_stop_frames(self):
        link = FakeLink(abort_after=3)
        with self.assertRaisesRegex(RuntimeError, "READY 已撤销"):
            trial.run(link, 2.0, clock=FakeClock(), sleep=lambda _: None)
        self.assertEqual(len(link.writes), 3)
        self.assertTrue(all(frame[2] == 0 for frame in link.writes))


if __name__ == "__main__":
    unittest.main()
