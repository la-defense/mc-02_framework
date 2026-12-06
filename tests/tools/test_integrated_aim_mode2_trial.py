"""mode 2 空仓人工脚本离线测试；只用假串口验证发送顺序。"""

import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import integrated_aim_mode2_trial as trial
from protocol_observer_serial import crc16


def status(pitch: float, mode: int = 1) -> bytes:
    """模拟 MCU 上行 43 字节状态。"""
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


class Mode2TrialTest(unittest.TestCase):
    def test_preflight_rejects_other_pitch_without_writing(self):
        link = FakeLink(initial_pitch=0.1)
        with self.assertRaisesRegex(RuntimeError, "未发送控制帧"):
            trial.run(link, clock=FakeClock(), sleep=lambda _: None)
        self.assertEqual(link.writes, [])

    def test_sends_zero_one_two_one_zero_in_order(self):
        link = FakeLink()
        trace = []
        result = trial.run(link, clock=FakeClock(), sleep=lambda _: None, trace=trace)
        modes = [frame[2] for frame in link.writes]
        self.assertEqual(len(modes), sum(result["sent_modes"].values()))
        self.assertEqual(result["trace_samples"], len(trace))
        self.assertEqual(result["crc_errors"], 0)
        self.assertTrue(all(len(frame) == 29 and crc16(frame[:27]) == struct.unpack_from("<H", frame, 27)[0]
                            for frame in link.writes))
        runs = [modes[0]]
        for mode in modes[1:]:
            if mode != runs[-1]:
                runs.append(mode)
        self.assertEqual(runs, [0, 1, 2, 1, 0])
        self.assertGreater(result["sent_modes"]["feed"], 0)
        self.assertTrue(all(frame[2] != 2 for frame in link.writes[:result["sent_modes"]["lift"] + result["sent_modes"]["spinup"]]))

    def test_ready_loss_stops_without_later_modes(self):
        link = FakeLink(abort_after=3)
        with self.assertRaisesRegex(RuntimeError, "READY 已撤销"):
            trial.run(link, clock=FakeClock(), sleep=lambda _: None)
        self.assertEqual(len(link.writes), 3)
        self.assertTrue(all(frame[2] == 0 for frame in link.writes))


if __name__ == "__main__":
    unittest.main()
