"""双轴小圆人工脚本的离线测试；不打开真实串口。"""

import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import integrated_aim_circle_trial as trial
from protocol_observer_serial import crc16


def status(yaw: float, pitch: float, mode: int = 1) -> bytes:
    """构造一份 CRC 正确的上行姿态，供串口解析器读入。"""
    payload = struct.pack("<2sB9fH", b"SP", mode, 1.0, 0.0, 0.0, 0.0,
                          yaw, 0.0, pitch, 0.0, 30.0, 0)
    return payload + struct.pack("<H", crc16(payload))


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        self.value += 0.005
        return self.value


class FakeLink:
    def __init__(self, abort_after: int | None = None):
        self.writes = []
        self.abort_after = abort_after

    def read(self, _):
        if not self.writes:
            return status(-0.6, 0.68)
        yaw, _, _, pitch, _, _ = struct.unpack_from("<6f", self.writes[-1], 3)
        measured_pitch = max(0.0, 0.68 - len(self.writes) * 0.01) if len(self.writes) < 68 else pitch
        mode = 0 if self.abort_after is not None and len(self.writes) >= self.abort_after else 1
        return status(yaw, measured_pitch, mode)

    def write(self, frame):
        self.writes.append(frame)
        return len(frame)


class CircleTrialTest(unittest.TestCase):
    def test_frame_is_mode_zero_and_has_no_speed_or_acceleration(self):
        frame = trial.mode_zero_frame(-0.6, -math.radians(5))
        self.assertEqual(len(frame), 29)
        self.assertEqual(frame[:3], b"SP\x00")
        self.assertEqual(crc16(frame[:27]), struct.unpack_from("<H", frame, 27)[0])
        yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc = struct.unpack_from("<6f", frame, 3)
        self.assertAlmostEqual(yaw, -0.6)
        self.assertAlmostEqual(pitch, -math.radians(5))
        self.assertEqual((yaw_vel, yaw_acc, pitch_vel, pitch_acc), (0.0,) * 4)
        with self.assertRaises(ValueError):
            trial.mode_zero_frame(math.nan, 0.0)

    def test_circle_targets_stay_within_five_degrees_and_return(self):
        center = -0.6
        for index in range(601):
            _, yaw, pitch = trial.circle_target(center, index * 0.01)
            self.assertLessEqual(abs(yaw - center), trial.RADIUS_RAD + 1e-7)
            self.assertLessEqual(abs(pitch), trial.RADIUS_RAD + 1e-7)
        _, yaw, pitch = trial.circle_target(center, 6.0)
        self.assertAlmostEqual(yaw, center)
        self.assertEqual(pitch, 0.0)

    def test_run_only_sends_mode_zero_then_saves_trace(self):
        link = FakeLink()
        trace = []
        result = trial.run(link, clock=FakeClock(), sleep=lambda _: None, trace=trace)
        self.assertEqual(result["sent_frames"], len(link.writes))
        self.assertEqual(result["trace_samples"], len(trace))
        self.assertEqual(result["crc_errors"], 0)
        self.assertGreater(result["circle_yaw_span_deg"], 0)
        self.assertGreater(result["circle_pitch_span_deg"], 0)
        self.assertTrue(all(frame[2] == 0 for frame in link.writes))
        self.assertTrue(any(row[1] == "circle" for row in trace))
        self.assertTrue(all(row[6] == 1 for row in trace))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "nested" / "circle.csv"
            trial.save_trace(path, trace)
            self.assertEqual(len(path.read_text(encoding="utf-8").splitlines()), len(trace) + 1)

    def test_ready_loss_stops_writes(self):
        link = FakeLink(abort_after=3)
        with self.assertRaisesRegex(RuntimeError, "READY 已撤销"):
            trial.run(link, clock=FakeClock(), sleep=lambda _: None)
        self.assertEqual(len(link.writes), 3)


if __name__ == "__main__":
    unittest.main()
