"""双向 SP 波形工具的离线回归；只构造内存帧，不访问串口或探针。"""

import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import aim_sp_trace_plot as plot


def down_frame(mode: int, yaw_deg: float = 0.0, pitch_deg: float = 0.0) -> bytes:
    """造一帧 29 字节的上位机控制帧，方便检查分包与目标角。"""
    body = struct.pack("<2sB6f", b"SP", mode, math.radians(yaw_deg), 0.0, 0.0,
                       math.radians(pitch_deg), 0.0, 0.0)
    return body + struct.pack("<H", plot.crc16_sp(body))


def up_frame(yaw_deg: float, pitch_deg: float, mode: int = 1) -> bytes:
    """造一帧 43 字节的 MCU 反馈，yaw/pitch 与下行使用相同的原始角符号。"""
    body = struct.pack("<2sB9fH", b"SP", mode, 1.0, 0.0, 0.0, 0.0,
                       math.radians(yaw_deg), 0.0, math.radians(pitch_deg), 0.0, 30.0, 0)
    return body + struct.pack("<H", plot.crc16_sp(body))


class AimSpTracePlotTest(unittest.TestCase):
    def test_split_frames_crc_and_bad_bytes_stay_visible(self):
        valid_down = down_frame(1, 179, -40)
        bad_up = bytearray(up_frame(180, -25))
        bad_up[14] ^= 1
        chunks = [
            {"time_ns": 1000000000000, "direction": "pc_to_mcu", "hex": valid_down[:7].hex()},
            {"time_ns": 1000100000000, "direction": "pc_to_mcu",
             "hex": (valid_down[7:] + down_frame(0)).hex()},
            {"time_ns": 1000110000000, "direction": "mcu_to_pc",
             "hex": (b"\xff" + bad_up + up_frame(181, -25)).hex()},
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "wire.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in chunks), encoding="utf-8")
            down, up, integrity = plot.read_wire(path)
        self.assertEqual([frame["mode"] for frame in down], [1, 0])
        self.assertEqual(len(up), 1)
        self.assertTrue(plot.empty_target(down[1]))
        self.assertEqual(integrity["mcu_to_pc"]["crc_errors"], 1)
        self.assertGreater(integrity["mcu_to_pc"]["discarded_bytes"], 0)
        self.assertEqual(integrity["pc_to_mcu"]["trailing_bytes"], 0)

    def test_nonfinite_and_partial_tail_are_reported(self):
        invalid = down_frame(1, 0, 0)
        invalid = invalid[:3] + struct.pack("<f", math.nan) + invalid[7:-2]
        invalid += struct.pack("<H", plot.crc16_sp(invalid))
        chunks = [{"time_ns": 1000000000000, "direction": "pc_to_mcu",
                   "hex": (invalid + down_frame(1, 1, 2)[:4]).hex()}]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "wire.jsonl"
            path.write_text(json.dumps(chunks[0]), encoding="utf-8")
            down, up, integrity = plot.read_wire(path)
        self.assertEqual((len(down), len(up)), (0, 0))
        self.assertEqual(integrity["pc_to_mcu"]["nonfinite_frames"], 1)
        self.assertEqual(integrity["pc_to_mcu"]["trailing_bytes"], 4)

    def test_target_age_clamp_and_cross_circle_error(self):
        down = [{"time_s": 1000.0, "mode": 0, "values": struct.unpack("<2sB6fH", down_frame(0))},
                {"time_s": 1000.1, "mode": 1,
                 "values": struct.unpack("<2sB6fH", down_frame(1, 179, -40))}]
        times = [frame["time_s"] for frame in down]
        self.assertIsNone(plot.target_at(down, times, 1000.05, 50, True, -25, 35))
        self.assertIsNone(plot.target_at(down, times, 1000.11, 50, False, -25, 35))
        self.assertIsNone(plot.target_at(down, times, 1000.16, 50, True, -25, 35))
        target = plot.target_at(down, times, 1000.11, 50, True, -25, 35)
        self.assertAlmostEqual(target[1], -25)
        self.assertAlmostEqual(plot.nearest_circle(target[0], 181), 179, places=4)

    def test_metrics_exclude_startup_and_disabled_samples(self):
        down = [{"time_s": 1000.1, "mode": 1,
                 "values": struct.unpack("<2sB6fH", down_frame(1, 179, -40))}]
        up = [{"time_s": t, "mode": 1,
               "values": struct.unpack("<2sB9fHH", up_frame(181, -25))}
              for t in (1000.11, 1000.31, 1000.51)]
        dap = [{"wall_time": 1000.0, "startup_complete": 0, "functions": 2},
               {"wall_time": 1000.10, "startup_complete": 1, "functions": 2},
               {"wall_time": 1000.30, "startup_complete": 1, "functions": 0}]
        summary = plot.summarize(down, up, dap, 120, True, -25, 35)
        self.assertEqual(summary["paired_samples"], 1)
        self.assertAlmostEqual(summary["yaw_abs_error_p50_deg"], 2, places=4)
        self.assertAlmostEqual(summary["pitch_abs_error_p50_deg"], 0, places=4)
        self.assertIsNone(summary["yaw_lag_candidate"])


if __name__ == "__main__":
    unittest.main()
