"""新版 mode 0 人工入口的离线测试；不打开真实串口。"""

from pathlib import Path
import math
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import integrated_aim_ramp_trial as trial
from protocol_observer_serial import crc16


def status(pitch: float, yaw: float = -2.0) -> bytes:
    """构造一份 CRC 正确的 43 字节上行姿态。"""
    payload = struct.pack("<2sB9fH", b"SP", 1, 1.0, 0.0, 0.0, 0.0,
                          yaw, 0.0, pitch, 0.0, 30.0, 0)
    return payload + struct.pack("<H", crc16(payload))


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        self.value += 0.005
        return self.value


class FakeLink:
    def __init__(self, initial_pitch: float = 0.68):
        self.initial_pitch = initial_pitch
        self.writes = []

    def read(self, _):
        return status(self.initial_pitch - min(len(self.writes) * 0.001, 0.5))

    def write(self, frame):
        self.writes.append(frame)
        return len(frame)


class RampTrialTest(unittest.TestCase):
    def test_finite_mode_zero_keeps_yaw_and_centers_pitch(self):
        frame = trial.mode_zero_target(-2.0)
        self.assertEqual(len(frame), 29)
        self.assertEqual(frame[:3], b"SP\x00")
        self.assertEqual(crc16(frame[:27]), struct.unpack_from("<H", frame, 27)[0])
        values = struct.unpack_from("<6f", frame, 3)
        self.assertAlmostEqual(values[0], -2.0)
        self.assertEqual(values[1:], (0.0,) * 5)
        with self.assertRaises(ValueError):
            trial.mode_zero_target(math.nan)

    def test_preflight_refuses_outside_hardstop_without_writing(self):
        link = FakeLink(initial_pitch=0.1)
        with self.assertRaisesRegex(RuntimeError, "未发送下行帧"):
            trial.run(link, 2.0, clock=FakeClock(), sleep=lambda _: None)
        self.assertEqual(link.writes, [])

    def test_bounded_run_sends_only_mode_zero_then_stops(self):
        link = FakeLink()
        trace = []
        result = trial.run(link, 2.0, clock=FakeClock(), sleep=lambda _: None, trace=trace)
        self.assertGreater(result["sent_frames"], 0)
        self.assertEqual(result["sent_frames"], len(link.writes))
        self.assertGreater(result["pitch_change_deg"], 0.0)
        self.assertEqual(result["observed_pitch_samples"], len(trace))
        self.assertGreater(result["measured_peak_dps"], 0.0)
        self.assertTrue(all(frame[2] == 0 for frame in link.writes))
        self.assertTrue(all(struct.unpack_from("<f", frame, 15)[0] == 0.0 for frame in link.writes))

    def test_rate_uses_angle_difference_and_trace_creates_parent(self):
        samples = [(index * 0.02, 0.15 - math.radians(30.0) * index * 0.02, 0.0)
                   for index in range(21)]
        summary = trial.measured_rate_summary(samples)
        self.assertAlmostEqual(summary["measured_peak_dps"], 30.0, places=2)
        self.assertAlmostEqual(summary["measured_p90_dps"], 30.0, places=2)
        self.assertIsNotNone(summary["time_to_5deg_s"])
        self.assertIsNotNone(summary["time_to_1deg_s"])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "nested" / "rate.csv"
            trial.save_trace(path, samples)
            self.assertEqual(len(path.read_text(encoding="utf-8").splitlines()), 22)


if __name__ == "__main__":
    unittest.main()
