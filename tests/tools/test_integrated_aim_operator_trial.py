"""空仓操作入口的离线编解码测试；不打开串口或启动执行器。"""

from pathlib import Path
import contextlib
import io
import itertools
import math
import struct
import sys
import types
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import integrated_aim_operator_trial as trial


def sample_status(mode=1, yaw=0.4, pitch=-0.2):
    """组一份有当前角度的 MCU 上行帧，供接收测试。"""
    payload = struct.pack("<2sB9fH", b"SP", mode, 1.0, 0.0, 0.0, 0.0,
                          yaw, 0.0, pitch, 0.0, 30.0, 7)
    return payload + struct.pack("<H", trial.crc16(payload))


class TrialProtocolTest(unittest.TestCase):
    def test_mode_frames_hold_current_angles_and_zero_feedforward(self):
        for mode in (1, 2):
            with self.subTest(mode=mode):
                frame = trial.command_frame(mode, 0.4, -0.2)
                self.assertEqual(len(frame), 29)
                self.assertEqual(frame[:3], b"SP" + bytes([mode]))
                self.assertEqual(trial.crc16(frame[:27]), struct.unpack_from("<H", frame, 27)[0])
                values = struct.unpack_from("<6f", frame, 3)
                self.assertAlmostEqual(values[0], 0.4)
                self.assertAlmostEqual(values[3], -0.2)
                self.assertEqual(values[1:3] + values[4:6], (0.0,) * 4)
        self.assertEqual(trial.command_frame(0, 99.0, 99.0).hex(),
                         "5350000000000000000000000000000000000000000000000000009971")
        for mode, yaw in ((3, 0.0), (1, math.nan)):
            with self.assertRaises(ValueError):
                trial.command_frame(mode, yaw, 0.0)

    def test_status_mode_is_not_command_echo(self):
        result = trial.status_frame(sample_status(mode=1))
        self.assertEqual(result["mode"], 1)
        self.assertAlmostEqual(result["yaw"], 0.4)
        self.assertAlmostEqual(result["pitch"], -0.2)
        self.assertEqual(result["bullet_count"], 7)
        bad = bytearray(sample_status())
        bad[10] ^= 1
        with self.assertRaises(ValueError):
            trial.status_frame(bytes(bad))

    def test_stream_joins_split_frames_and_stop_is_mode_zero(self):
        frame = sample_status()

        class FakeLink:
            def __init__(self):
                self.parts = [b"x" + frame[:8], frame[8:]]
                self.writes = []

            def read(self, _):
                return self.parts.pop(0) if self.parts else b""

            def write(self, data):
                self.writes.append(data)
                return len(data)

        link = FakeLink()
        reader = trial.StatusReader()
        self.assertIsNone(reader.poll(link))
        self.assertEqual(reader.poll(link)["mode"], 1)
        self.assertEqual(reader.count, 1)
        with mock.patch.object(trial.time, "sleep"):
            trial.stop_with_mode_zero(link)
        self.assertEqual(len(link.writes), 30)
        self.assertTrue(all(data[2] == 0 for data in link.writes))

    def test_mode_zero_preflight_never_sends_active_mode(self):
        class FakePort:
            def __init__(self):
                self.writes = []

            def __enter__(self):
                return self

            def __exit__(self, *_):
                return False

            def write(self, data):
                self.writes.append(data)
                return len(data)

            def read(self, _):
                return sample_status(pitch=0.68)  # 即使超过动作范围，只读预检仍可报告姿态。

        port = FakePort()
        ticks = itertools.count()
        argv = ["trial", "--port", "FAKE", "--mode", "0", "--seconds", "0.5",
                "--empty-bench-confirmed"]
        with mock.patch.object(sys, "argv", argv), \
             mock.patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=lambda *a, **k: port)}), \
             mock.patch.object(trial.time, "monotonic", side_effect=lambda: next(ticks) * 0.02), \
             mock.patch.object(trial.time, "sleep"), contextlib.redirect_stdout(io.StringIO()) as output:
            trial.main()
        self.assertIn("preflight_status", output.getvalue())
        self.assertTrue(port.writes)
        self.assertTrue(all(data[2] == 0 for data in port.writes))


if __name__ == "__main__":
    unittest.main()
