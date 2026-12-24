"""四髋的接收、丢帧和静止窗口测试。只构造内存字节，不打开适配器。"""
from dataclasses import replace
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import hip_feedback as rx, hip_listen as listen


def frame(t, motor=1, p=0x8000, flags=0, v=2048, torque=2048):
    """构造测试反馈，不依赖 C 解码；按 24 位整体打包速度和扭矩。"""
    data = bytes([flags*16 + motor]) + p.to_bytes(2, "big")
    data += (v*4096 + torque).to_bytes(3, "big") + bytes((23, 26))
    return rx.Frame(t, motor, "std_rx", 8, data)


def envelope(data, ctl=8):
    return bytes([170, 17, ctl]) + data.can_id.to_bytes(4, "little") + data.data + b"\x55"


def static():
    """每台 6 帧，周期 25 ms，共同时间超过 100 ms。"""
    return [frame(n*25_000 + i*100, i) for n in range(6) for i in range(1, 5)]


class FeedbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.table = rx.profiles()

    def test_ids_and_both_ends(self):
        for i, label in enumerate(("LF", "RF", "RB", "LB"), start=1):
            for p, vt, sign in ((0, 0, -1), (65535, 4095, 1)):
                result, f = rx.decode(frame(0, i, p, v=vt, torque=vt), self.table)
                self.assertEqual((result, f["label"], f["motor_id"]), ("candidate", label, i))
                self.assertEqual([f[k] for k in ("p_rad", "v_rad_s", "t_nm")], [12.5*sign, 45*sign, 54*sign])

    def test_reject_not_rx_or_bad_layout(self):
        valid = frame(1)
        for kind in ("extended", "remote", "tx", "extended_remote"):
            self.assertEqual(rx.decode(replace(valid, kind=kind), self.table)[0], "not_std_rx")
        for delta in ({"dlc": 7}, {"dlc": 9}, {"data": valid.data[:7]}, {"data": valid.data+b"\0"}):
            self.assertEqual(rx.decode(replace(valid, **delta), self.table)[0], "bad_length")
        self.assertEqual(rx.decode(replace(valid, can_id=54), self.table)[0], "other_id")

    def test_wrong_id_and_status_do_not_refresh_one_channel(self):
        # 三台继续有帧。LF 的末帧必须仍是错号前的有效记录。
        rows = static()
        rows.extend((replace(frame(149_000, 2), can_id=1), frame(151_000, flags=1),
                     frame(152_000, flags=8), frame(153_000, flags=3), frame(154_000, p=0x33)))
        rows.extend(frame(155_000, i) for i in (2, 3, 4))
        result = rx.analyze(rows, 165_000, 30_000)
        self.assertFalse(result["candidate_static_window"])
        self.assertEqual(result["hips"]["LF"]["last_us"], 125_100)
        self.assertIn("stale_or_gap", result["hips"]["LF"]["issues"])
        self.assertFalse(result["hips"]["RF"]["issues"])
        self.assertEqual(result["counts"], dict(candidate=27, id_mismatch=1, enabled=1,
                                                fault_or_unknown=2, ambiguous_reply=1))

    def test_ambiguous_parameter_reply_and_fault(self):
        for marker in (0x33, 0x55, 0xaa):
            self.assertEqual(rx.decode(frame(0, p=marker), self.table)[0], "ambiguous_reply")
            self.assertEqual(rx.decode(frame(0, p=marker, flags=1), self.table)[0], "enabled")
        for state in range(2, 16):
            self.assertEqual(rx.decode(frame(0, flags=state), self.table)[0], "fault_or_unknown")

    def test_blank_and_partial_have_no_position(self):
        for rows in ([], [f for f in static() if f.can_id != 4]):
            result = rx.analyze(rows, 135_000, 30_000)
            self.assertFalse(result["candidate_static_window"])
            self.assertIsNone(result["hips"]["LB"]["p_rad"])
            self.assertIsNone(result["hips"]["LB"]["last_us"])
            self.assertEqual("no_frames" in result["stream_issues"], not rows)

    def test_time_jump_or_future(self):
        result = rx.analyze([frame(-1), frame(5), frame(4), frame(10)], 9, 8)
        self.assertEqual(result["counts"], dict(time_error=3, candidate=1))
        self.assertEqual(result["hips"]["LF"]["last_us"], 5)
        for end, age in ((0, 10), (1, -1), (1.5, 3)):
            with self.assertRaises(ValueError):
                rx.analyze([], end, age)

    def test_repeat_time_and_nonoverlap(self):
        rows = [frame(t, i) for t in (0, 0, 0, 100_000, 100_000) for i in range(1, 5)]
        result = rx.analyze(rows, 110_000, 120_000)
        self.assertIn("too_few_or_too_short", result["hips"]["LB"]["issues"])
        rows = [replace(f, rx_us=f.rx_us + 200_000*(f.can_id-1)) for f in static()]
        result = rx.analyze(sorted(rows, key=lambda x: x.rx_us), 730_000, 800_000)
        self.assertIn("no_shared_window", result["stream_issues"])

    def test_internal_gap(self):
        result = rx.analyze([f for f in static() if f.rx_us != 50_100], 134_000, 30_000)
        self.assertIn("stale_or_gap", result["hips"]["LF"]["issues"])
        self.assertEqual(result["hips"]["LF"]["max_gap_us"], 50_000)

    def test_static_spread_speed_and_damaged_stream(self):
        good = rx.analyze(static(), 130_000, 30_000)
        self.assertTrue(good["candidate_static_window"])
        self.assertFalse(good["motor_output_authorized"])
        for extra in (frame(126_000, p=65535), frame(126_000, p=0), frame(126_000, v=2222)):
            r = rx.analyze([*static(), extra], 130_000, 30_000)
            self.assertIn("not_static_or_wrapped", r["hips"]["LF"]["issues"])
        self.assertFalse(rx.analyze(static(), 130_000, 30_000, stream_issues=["tail_bytes"])["candidate_static_window"])

    def test_csv_does_not_guess_columns_or_base(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.csv"
            for wrong in ("bad,header", ",".join(rx.FIELDS)+"\n1,AB,std_rx,8,00",
                          ",".join(rx.FIELDS)+"\n1,1,std_rx,8,GG", ",".join(rx.FIELDS)+"\n1,1,std_rx,8"):
                path.write_text(wrong, encoding="utf-8")
                with self.assertRaises(ValueError):
                    list(rx.read_csv(path))


class SerialReplayTests(unittest.TestCase):
    def test_every_split_and_back_to_back(self):
        data = envelope(frame(0, 2)) + envelope(frame(0, 3))
        for n in range(len(data)+1):
            parser = listen.SerialFrames()
            rows = parser.feed(data[:n], 5) + parser.feed(data[n:], 7)
            self.assertEqual([r.can_id for r in rows], [2, 3])
            self.assertEqual([r.rx_us for r in rows], [5 if n >= 16 else 7, 5 if n == 32 else 7])
            self.assertFalse(parser.finish())

    def test_resync_bad_command_remote_and_trailing_bytes(self):
        parser = listen.SerialFrames()
        good = envelope(frame(0))
        nonrx = b"\xaa\x12" + good[2:]
        data = b"\0\1" + nonrx + envelope(frame(0), 0x88) + good + good[:2]
        frames = parser.feed(data, 1)
        self.assertNotEqual(frames[0].kind, "std_rx")
        self.assertEqual(frames[1].kind, "std_rx")
        self.assertEqual(parser.finish(), {"desync_bytes": 2, "not_rx_12": 1, "tail_bytes": 2})

    def test_port_identity_using_only_fixture(self):
        fixture = SimpleNamespace(device="COM999", vid=0x2e88, pid=0x4603, serial_number="sim")
        self.assertEqual(listen.require_adapter([fixture], "com999", "sim"), "COM999")
        for ports, name, sn in (([], "COM999", "sim"), ([fixture], "COM998", "sim"),
                                ([fixture], "COM999", "other"), ([fixture]*2, "COM999", "sim")):
            with self.assertRaises(ValueError):
                listen.require_adapter(ports, name, sn)

    def test_report_origin_and_interruption(self):
        # 计时用递增整数代替系统时钟。一个异常不能把前面保存的字节变成可信的完整窗口。
        for reason, status in (("enabled", 1), ("fault_or_unknown", 8), ("OSError", 0)):
            with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
                path = Path(tmp)
                first = envelope(frame(0, flags=status))
                blocks = iter([first])

                def read():
                    try:
                        return next(blocks)
                    except StopIteration:
                        raise OSError("fixture")

                result = listen.collect(read, path, 1, 60_000, "MOCK", clock=iter(range(0, 20_000, 1000)).__next__)
                meta = json.loads((path / "capture.json").read_text(encoding="utf-8"))
                self.assertEqual(meta["origin"], "synthetic_replay")
                self.assertEqual(meta["application_tx_frames"], 0)
                self.assertEqual(meta["stop_reason"], reason)
                self.assertEqual((path / "serial.bin").read_bytes(), first)
                self.assertIn(reason, result["stream_issues"])
                self.assertFalse(result["candidate_static_window"])
