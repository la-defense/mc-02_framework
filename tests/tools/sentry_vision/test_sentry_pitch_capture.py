"""以假探针校验同拍记录、120 秒时基与停读规则。全程不建网络连接、不发控制帧。"""

import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/sentry_vision"))
import sentry_pitch_capture as capture


def saved_row(seq, tick, *, rx=0, unsafe=0, motion=False, flags=0, alarm=0):
    """独立按记录格式组装内存字。unsafe 仅为累计计数，不能发往设备。"""
    data = [0] * 36
    data[:7] = [seq, tick, seq * 10, rx, 0, 0, unsafe]
    data[7] = 1 | 512 | 16384 | 32768 | flags
    data[8] = (2 << 18) | (2 << 20) | (3 << 27)
    data[10:12] = [100 + tick, tick - 1]
    data[15:17] = [0xC0200000, 0x3E800000]  # -2.5° 与 +0.25°/s。
    data[25] = tick // 14
    data[29] = alarm
    data[35] = seq
    if motion:
        data[7] |= 2 | 256 | 1024 | 2048 | 65536 | (1 << 20)
        data[8] = (3 << 18) | (3 << 20) | (2 << 22) | (3 << 24) | (1 << 27)
        data[13] = data[14] = 0xC0400000
        data[17] = 0x3F800000
        data[18] = tick - 2
        data[27] = tick
        data[30:34] = [1, 0x3F800000, 0x3F800000, 0x3F800000]
    return seal(data)


def dual_down_ready(raw):
    """模拟遥控完成双下准备，软件收到请求，但三项机构都没有许可。"""
    raw[7] |= 2 | (1 << 16)
    raw[8] = (2 << 18) | (2 << 20) | (1 << 27)
    return seal(raw)


def seal(data):
    """按小端 32 位字复算，测试还会单独破坏已封好的内容。"""
    h = 2166136261
    for word in data[:34]:
        h = ((h ^ word) * 16777619) % (2 ** 32)
    data[34] = h
    return data


class Simulated:
    """模拟 20 ms 一行和分批到达。每次读取推进测试时钟，不用等待真实时间。"""

    def __init__(self, change=None, first=77):
        self.now = 0
        self.calls = 0
        self.first = first
        self.change = change

    def clock(self):
        return self.now

    def batch(self, previous, *, save_block=None):
        self.calls += 1
        count = 1 if previous is None else 4
        first = self.first if previous is None else previous + 1
        self.now += count * 20_000_000
        for n in range(first, first + count):
            i = n - self.first
            raw = saved_row(n, 1000 + 20 * i)
            if self.change:
                raw = self.change(i, raw)
            if save_block is not None:
                # 这里每次只合成一行。多行回包的顺序由 MemoryProbe 覆盖。
                save_block([raw], self.now - 1_000_000, self.now)
            yield raw, self.now - 1_000_000, self.now


# 地址只在假响应内使用；正式采集只允许从已交付 ELF 解析。
SIM_INFO = dict(identity=0x24000080, ring=0x20001200, expected=list(range(12)), build_id="1" * 40, sha256="2" * 64)


class MemoryProbe:
    """用内存模拟逐行应答、回绕和分片。不绑定端口，不接触正在运行的调试器。"""

    def __init__(self, info=SIM_INFO):
        self.info = info
        self.newest = 71
        self.commands = []
        self.pending = b"OpenOCD test\r\n> "
        self.closed = False
        self.state = "running"
        self.identity = list(info["expected"])
        self.partial = self.wrong_address = self.timeout = False
        self.fragment = 149

    def settimeout(self, seconds):
        assert 0.0 < seconds <= 0.65

    def close(self):
        self.closed = True

    def recv(self, size):
        if self.timeout:
            raise TimeoutError("synthetic timeout")
        size = min(size, self.fragment)
        data = self.pending[:size]
        self.pending = self.pending[size:]
        return data

    def slot(self, seq):
        return saved_row(seq, 1000 + 20 * seq)

    def words(self, address, count):
        base = self.info["ring"]
        if address == base and count == 8:
            return [*capture.HEADER, self.newest, 0, 0]
        if address == self.info["identity"] and count == 12:
            return self.identity
        pos, remainder = divmod(address - base - 32, 144)
        assert remainder == 0 and 0 <= pos < 72 and count in (36, 72, 108)
        assert pos + count // 36 <= 72
        payload = []
        for i in range(pos, pos + count // 36):
            seq = self.newest - (self.newest - i - 1) % 72
            payload.extend(self.slot(seq))
        return payload[:-1] if self.partial else payload

    def sendall(self, data):
        assert not self.pending.strip() and not self.closed
        command = data.decode("ascii").strip()
        self.commands.append(command)
        if command == "targets":
            lines = ["0* mc02.cpu0 cortex_m little mc02.cpu0 " + self.state]
        else:
            op, addr, n = command.split()
            assert op == "mdw"
            address = int(addr, 16)
            words = self.words(address, int(n))
            lines = []
            for i in range(0, len(words), 8):
                start = address + 4 * i + (4 if i and self.wrong_address else 0)
                lines.append(f"0x{start:08x}: " + " ".join(f"{word:08x}" for word in words[i:i + 8]))
        self.pending = (command + "\r\n" + "\r\n".join(lines) + "\r\n> ").encode("ascii")


class PitchCaptureTest(unittest.TestCase):
    """错误必须留下证据，不允许插值、忽略缺行或自动重连。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dest = Path(self.tmp.name) / "run"
        self.notices = []

    def record(self, sim, passive=False):
        return capture.collect(self.dest, sim, "1" * 40, passive=passive, clock=sim.clock,
                               notify=self.notices.append, pause=lambda _: None)

    def summary(self):
        return json.loads((self.dest / "summary.json").read_bytes())

    def test_window(self):
        result = self.record(Simulated())
        self.assertEqual(result["rows"], 6001)
        self.assertEqual(result["elapsed_ms"], 120000)
        self.assertEqual(result["outcome"], "idle_ok")
        self.assertEqual(self.summary()["last"]["angle_deg"], -2.5)
        self.assertEqual(self.summary()["last"]["rate_dps"], 0.25)
        self.assertIsNone(result["last"]["torque_ref"])  # 不把失能当作一次有效零力矩计算。
        self.assertTrue((self.dest / "samples.jsonl").is_file())

    def test_gimbal_only_is_never_the_stop_position(self):
        # 即使上电后还没有 READY 或功能许可，也不能把左下右中写成停机档。
        raw = saved_row(1, 800)
        raw[8] |= 1 << 20
        row = capture.decode(seal(raw), 1)
        self.assertFalse(capture.quiet(row))
        self.assertFalse(capture.idle(row))
        raw = saved_row(2, 820, motion=True)
        raw[7] |= 1 << 25
        raw[8] = (2 << 18) | (3 << 20) | (2 << 24) | (1 << 27)
        row = capture.decode(seal(raw), 2)
        self.assertEqual((row["motion"], row["functions"]), (4, 2))
        self.assertFalse(capture.quiet(row))
        self.assertFalse(row["selected"])
        for word, bit in ((7, 5), (7, 13), (7, 25), (8, 18), (8, 22), (8, 24), (8, 26)):
            bad = raw.copy()
            bad[word] ^= 1 << bit
            with self.subTest(word=word, bit=bit), self.assertRaises(capture.Stop):
                capture.decode(seal(bad), 2)

    def test_dual_down_standby_is_not_unarmed(self):
        sim = Simulated(lambda i, raw: dual_down_ready(raw))
        result = capture.collect(self.dest, sim, "1" * 40, standby=True, clock=sim.clock,
                                 notify=self.notices.append, pause=lambda _: None)
        self.assertEqual(result["outcome"], "standby_ok")
        self.assertFalse(capture.idle(result["last"]))
        self.assertTrue(capture.quiet(result["last"]))
        self.assertEqual(capture.audit(self.dest)["outcome"], "standby_ok")
        report = capture.check_unloaded(self.dest)
        self.assertEqual(report["source_outcome"], "standby_ok")
        self.assertTrue(report["diagnostic_only"])
        self.assertEqual((report["safe_rows"], report["ready_rows"], report["first_ready_ms"]),
                         (0, 6001, 0))
        with self.assertRaisesRegex(capture.Stop, "READY.*SAFE"):
            capture.previous_idle(self.dest, SIM_INFO)  # 必须说清是 READY，并非发现电机输出。
        row = dual_down_ready(saved_row(77, 1600))
        row[8] |= 2 << 24  # 低力矩或还没开始计算也不能掩盖云台许可。
        sample = capture.decode(seal(row), 77)
        with self.assertRaises(capture.Stop):
            capture.Timeline(False, standby=True).add(sample, 0, 0, 0)

    def test_unloaded_across_ready(self):
        # 无人拨档，1 秒后 READY。按 MCU 时标核对全程 120 秒。
        sim = Simulated(lambda i, raw: raw if i < 50 else dual_down_ready(raw))
        result = capture.collect(self.dest, sim, SIM_INFO["build_id"], unloaded=True,
                                 elf_sha=SIM_INFO["sha256"], clock=sim.clock,
                                 notify=self.notices.append, pause=lambda _: None)
        self.assertEqual(result["outcome"], "unloaded_ok")
        self.assertEqual(result["elapsed_ms"], 120000)
        self.assertEqual((result["safe_rows"], result["ready_rows"]), (50, 5951))
        self.assertEqual(result["first_ready_ms"], 1000)
        self.assertEqual(capture.audit(self.dest)["outcome"], "unloaded_ok")
        # 时间、工具和固件都一致也不能把独立卸力检查拿去做严格前置。
        with self.assertRaisesRegex(capture.Stop, "卸力.*SAFE"):
            capture.previous_idle(self.dest, SIM_INFO)

    def test_unloaded_only_reports_the_sampled_software_state(self):
        for prepared in (False, True):
            self.dest = Path(self.tmp.name) / str(prepared)
            sim = Simulated(lambda i, raw: dual_down_ready(raw) if prepared else raw)
            with self.subTest(prepared=prepared), patch.object(capture, "WINDOW_MS", 80):
                capture.collect(self.dest, sim, SIM_INFO["build_id"], unloaded=True,
                                elf_sha=SIM_INFO["sha256"], clock=sim.clock,
                                notify=self.notices.append, pause=lambda _: None)
                report = capture.check_unloaded(self.dest)
                self.assertTrue(report["software_unloaded"] and report["diagnostic_only"])
                self.assertEqual(report["source_outcome"], "unloaded_ok")
                self.assertEqual(report["first_ready_ms"], 0 if prepared else None)
                self.assertEqual(report["ready_rows"], 5 if prepared else 0)
                with self.assertRaisesRegex(capture.Stop, "卸力.*SAFE"):
                    capture.previous_idle(self.dest, SIM_INFO)
                # 修改统计而不动原始行，也必须被重新计算识别出来。
                summary = self.summary()
                summary["ready_rows"] += 1
                (self.dest / "summary.json").write_text(json.dumps(summary), encoding="utf8")
                with self.assertRaisesRegex(capture.Stop, "汇总"):
                    capture.check_unloaded(self.dest)

    def test_unloaded_rejects_single_bad_row_and_never_relabels_it_safe(self):
        # 只改第 3 行。两侧都是真正的双下 READY，避免只核对首尾也能通过。
        cases = {"chassis": (8, 24), "gimbal": (8, 25), "shooter": (8, 26),
                 "online": (7, 3), "cache": (7, 2), "friction": (7, 13), "target": (7, 8),
                 "no_enable": (7, 16), "no_ready": (7, 1), "motion": (8, 22), "rx": (3, 0),
                 "mode_count": (6, 0), "fault": (9, 0), "alarm": (29, 0), "torque": (17, 0)}
        for name in (*cases, "ready_lost", "wrong_switch", "tilt", "driving"):
            def change(i, raw):
                if i != 2:
                    return dual_down_ready(raw)
                if name == "ready_lost":
                    return raw  # 本轮已获得 READY，不能无缘无故退回 SAFE。
                if name == "wrong_switch":
                    raw[8] |= 1 << 20  # 左下右中，即使没有准备也不能作为双下。
                    return seal(raw)
                if name == "driving":
                    return saved_row(raw[0], raw[1], motion=True)
                dual_down_ready(raw)
                if name == "tilt":
                    raw[15] = 0x41100000  # +9°，超出本项检查允许的姿态范围。
                else:
                    word, bit = cases[name]
                    raw[word] ^= 1 << bit
                return seal(raw)

            sim = Simulated(change)
            self.dest = Path(self.tmp.name) / name
            with self.subTest(name=name), self.assertRaises(capture.Stop):
                capture.collect(self.dest, sim, "1" * 40, unloaded=True, clock=sim.clock,
                                notify=self.notices.append, pause=lambda _: None)
            self.assertEqual(self.summary()["outcome"], "failed")
            self.assertEqual(sim.calls, 2)

    def test_unloaded_does_not_change_strict_modes(self):
        for options in (dict(passive=True), dict(passive=False, standby=True),
                        dict(passive=False, prior={})):
            with self.subTest(options=options), self.assertRaises(capture.Stop):
                capture.Timeline(**options, unloaded=True)
        ready = capture.decode(dual_down_ready(saved_row(77, 1000)), 77)
        for passive in (False, True):
            with self.subTest(passive=passive), self.assertRaisesRegex(capture.Stop, "READY.*SAFE"):
                capture.Timeline(passive).add(ready, 0, 0, 0)
        safe = capture.decode(saved_row(77, 1000), 77)
        with self.assertRaises(capture.Stop):
            capture.Timeline(False, standby=True).add(safe, 0, 0, 0)

    def test_unload_file_check_never_connects(self):
        with patch.object(capture, "WINDOW_MS", 80):
            self.record(Simulated())
            args = ["capture", "--check-unloaded", str(self.dest)]
            with patch.object(sys, "argv", args), patch("sys.stdout", new_callable=io.StringIO) as out, \
                    patch.object(capture, "installed", side_effect=AssertionError("离线检查不查设备")):
                capture.main()
                result = json.loads(out.getvalue())
            self.assertEqual(result["safe_rows"], 5)
            self.assertIsNone(result["first_ready_ms"])
            self.assertEqual(self.summary()["outcome"], "idle_ok")

    def test_unload_abbreviation_must_not_start_a_probe(self):
        # 敲了一半的参数不能自动选择需要连接探针的模式。
        with patch.object(sys, "argv", ["capture", "--unl"]), patch("sys.stderr", new_callable=io.StringIO), \
                patch.object(capture, "installed", side_effect=AssertionError("不应查设备")):
            with self.assertRaises(SystemExit) as rejected:
                capture.main()
            self.assertEqual(rejected.exception.code, 2)

    def test_ref_accepted_does_not_mean_applied(self):
        row = capture.decode(saved_row(1, 800, motion=True), 1)
        self.assertTrue(row["calculated"] and row["accepted"])
        self.assertEqual(row["torque_ref"], 1.0)
        self.assertEqual(row["dm_torque"], 0.0)
        self.assertEqual(row["goal_deg"], -3.0)

    def test_torn_corrupt_mislabelled(self):
        for index in range(36):
            data = saved_row(81, 1000)
            data[index] ^= 8
            with self.subTest(index=index), self.assertRaises(capture.Stop):
                capture.decode(data, 81)
        for index, value in ((15, 0x7FC00000), (10, 0), (11, 900), (7, 0), (29, 4)):
            data = saved_row(81, 1000)
            data[index] = value
            with self.subTest(index=index), self.assertRaises(capture.Stop):
                capture.decode(seal(data), 81)

    def test_idle_must_stay_idle(self):
        def change(i, w):
            return saved_row(w[0], w[1], motion=True) if i == 11 else w

        sim = Simulated(change)
        with self.assertRaises(capture.Stop):
            self.record(sim)
        self.assertEqual(sim.calls, 4)
        self.assertEqual(self.summary()["outcome"], "failed")
        self.assertTrue((self.dest / "events.jsonl").read_bytes())

    def test_no_retry_on_disconnect(self):
        def change(i, w):
            if i == 7:
                raise OSError("timeout")
            return w

        sim = Simulated(change)
        with self.assertRaises(OSError):
            self.record(sim)
        self.assertEqual(self.summary()["rows"], 7)
        self.assertEqual(sim.calls, 3)
        self.assertEqual(len((self.dest / "samples.jsonl").read_text().splitlines()), 7)

    def test_skipped_sequence(self):
        def change(i, w):
            if i == 6:
                w[0] += 1
                w[-1] = w[0]
            return seal(w)

        with self.assertRaises(capture.Stop):
            self.record(Simulated(change))
        self.assertEqual(self.summary()["outcome"], "failed")

    def test_short_request_cannot_hide_in_later_release(self):
        def change(i, w):
            # 缓存一直显示模式 0，只有累计计数暴露了两次观察之间的危险请求。
            if i >= 5950:
                w[3] = 2
                w[6] = 1
            return seal(w)

        with self.assertRaises(capture.Stop):
            self.record(Simulated(change), passive=True)
        r = self.summary()
        self.assertEqual(r["stop_row"], 5951)
        self.assertEqual(r["elapsed_ms"], 124000)
        self.assertEqual(r["rows"] - r["stop_row"], 250)
        self.assertEqual(sum(t.startswith("STOP_TRIAL") for t in self.notices), 1)
        self.assertEqual(r["outcome"], "failed")

        report = capture.check_stop_tail(self.dest)
        self.assertEqual(report["outcome"], "failed")
        self.assertTrue(report["diagnostic_only"])
        self.assertEqual(report["trigger_ms"], 119000)
        self.assertEqual(report["tail_rows"], 250)
        self.assertEqual(report["tail_ms"], 5000)
        self.assertEqual(report["min_deg"], -2.5)
        self.assertEqual(report["max_deg"], -2.5)
        self.assertTrue(report["last_quiet"])
        with self.assertRaisesRegex(capture.Stop, "未通过"):
            capture.audit(self.dest)  # 告警后的读数只能诊断，不能洗成通过。

    def test_tail_event_and_samples_must_agree(self):
        def change(i, words):
            if i >= 55:
                words[3] = words[6] = 1
            if i >= 56:
                words[15] = 0xC0800000  # 告警后从 -2.5° 到 -4°。
            return seal(words)

        with patch.object(capture, "WINDOW_MS", 1200):
            with self.assertRaises(capture.Stop):
                self.record(Simulated(change), passive=True)
            report = capture.check_stop_tail(self.dest)
            self.assertEqual(report["min_deg"], -4.0)
            self.assertEqual(report["trigger_deg"], -2.5)
            self.assertEqual(report["last_deg"], -4.0)
            path = self.dest / "events.jsonl"
            events = [json.loads(line) for line in path.read_text(encoding="utf8").splitlines()]
            events[0]["idx"] += 1  # 即使有人一起更新文件散列，也要从累计计数重算告警点。
            path.write_text("".join(json.dumps(row) + "\n" for row in events), encoding="utf8")
            summary = self.summary()
            summary["events_sha256"] = capture.digest(path)
            (self.dest / "summary.json").write_text(json.dumps(summary), encoding="utf8")
            with self.assertRaisesRegex(capture.Stop, "事件"):
                capture.check_stop_tail(self.dest)

    def test_slots_split_at_wrap(self):
        self.assertEqual(list(capture.blocks(70, 75)), [(70, 2), (0, 3)])
        self.assertEqual(list(capture.blocks(None, 156)), [(11, 1)])
        for cursor, newest in ((1, 86), (22, 10), (0, 0)):
            with self.assertRaises(capture.Stop):
                list(capture.blocks(cursor, newest))

    def test_channel_single_connection_wrap_and_allowlist(self):
        dev = MemoryProbe()
        with patch("socket.create_connection", return_value=dev) as connect, \
                patch.object(capture.time, "monotonic", return_value=0) as now:
            with capture.Channel(SIM_INFO) as channel:
                block = list(channel.batch(None))
                self.assertEqual(capture.decode(block[0][0], 71)["tick"], 2420)
                now.return_value = 42  # 整个会话不受第一批 650 ms 的期限限制。
                dev.newest = 76
                rows = list(channel.batch(71))
                self.assertEqual([r[0][0] for r in rows], [72, 73, 74, 75, 76])
                self.assertEqual(list(channel.batch(76)), [])
                self.assertIn("mdw 0x20001220 108", dev.commands)
                reads = len(dev.commands)
                for invalid in ("reset", "halt", "resume", "mww 0x20001200 0", "mdw 0x20000000 32",
                                "mdw 0x20001220 160", "mdw 0x20001220 32; halt", "mdw 0x24000080 32"):
                    with self.subTest(command=invalid), self.assertRaises(ValueError):
                        channel.command(invalid)
                self.assertEqual(len(dev.commands), reads)
            self.assertTrue(dev.closed)
            connect.assert_called_once_with(("127.0.0.1", 4444), timeout=0.65)

    def test_channel_bad_replies_stop_without_retry(self):
        for attr, value in (("state", "unknown"), ("state", "halted"), ("partial", True),
                            ("identity", [60] * 12), ("wrong_address", True), ("timeout", True)):
            dev = MemoryProbe()
            with self.subTest(case=attr, value=value), patch("socket.create_connection", return_value=dev) as connect:
                with self.assertRaises((capture.Stop, capture.live.ProbeIOError)):
                    with capture.Channel(SIM_INFO) as channel:
                        setattr(dev, attr, value)
                        list(channel.batch(None))
                self.assertTrue(dev.closed)
                self.assertEqual(connect.call_count, 1)
                if attr in ("state", "timeout"):
                    self.assertEqual(dev.commands, ["targets"])
                if attr == "identity":
                    self.assertEqual(len(dev.commands), 2)

    def test_channel_hard_deadline(self):
        dev = MemoryProbe()
        with patch("socket.create_connection", return_value=dev), \
                patch.object(capture.time, "monotonic", return_value=0) as now:
            with capture.Channel(SIM_INFO) as channel:
                now.side_effect = [0.1, 0.8]
                with self.assertRaises(capture.live.ProbeIOError):
                    list(channel.batch(None))
        self.assertEqual(dev.commands, ["targets"])

    def test_audit_from_raw_words(self):
        with patch.object(capture, "WINDOW_MS", 120):
            self.record(Simulated())
            self.assertEqual(capture.audit(self.dest)["rows"], 9)
            # 模拟目录没有已核验版本的 ELF 散列，不能用于申请下一次观察。
            with self.assertRaises(capture.Stop):
                capture.previous_idle(self.dest, SIM_INFO)
            path = self.dest / "samples.jsonl"
            lines = path.read_bytes().splitlines()
            row = json.loads(lines[1])
            row["d"]["angle_deg"] = 0.0
            lines[1] = json.dumps(row).encode()
            path.write_bytes(b"\n".join(lines) + b"\n")
            with self.assertRaisesRegex(capture.Stop, "samples"):
                capture.audit(self.dest)
            summary = self.summary()
            summary["samples_sha256"] = capture.digest(path)
            (self.dest / "summary.json").write_text(json.dumps(summary), encoding="utf8")
            with self.assertRaisesRegex(capture.Stop, "派生列"):
                capture.audit(self.dest)

    def test_only_fresh_consistent_commands_pair(self):
        row = saved_row(77, 2000, motion=True, rx=1)
        row[4] = 1990
        row[7] |= 4 | 8 | 16 | 32 | (1 << 17) | (1 << 23) | (1 << 24)
        row[8] |= 1 << 16
        row[12] = row[13]
        d = capture.decode(seal(row), 77)
        self.assertEqual(d["request_deg"], -3.0)
        self.assertTrue(d["visual_pair"])
        for i, value in ((4, 1949), (11, 1994), (12, 0x41D00000), (17, 0x40800000), (18, 1979),
                         (24, 0x3F800000), (27, 2008), (7, row[7] ^ (1 << 20)), (7, row[7] ^ (1 << 24))):
            changed = row.copy()
            changed[i] = value
            with self.subTest(index=i), self.assertRaises(capture.Stop):
                capture.decode(seal(changed), 77)
        row[7] |= 1 << 18
        self.assertFalse(capture.decode(seal(row), 77)["paired"])
        row[7] ^= 1 << 18
        row[14] = 0
        self.assertFalse(capture.decode(seal(row), 77)["paired"])

    def test_no_vision_not_a_following_run(self):
        with patch.object(capture, "WINDOW_MS", 1200), self.assertRaisesRegex(capture.Stop, "视觉闭环"):
            self.record(Simulated(), passive=True)

    def test_stale_remote_and_clock_jump(self):
        for index, value, pattern in ((25, 79, "遥控计数"), (10, 1100, "姿态序号"),
                                      (2, 770, "控制时标"), (5, 1, "校验错误")):
            def change(i, w):
                w[index] = value if index != 5 or i else 0
                return seal(w)

            self.dest = Path(self.tmp.name) / str(index)
            with self.subTest(index=index), self.assertRaisesRegex(capture.Stop, pattern):
                self.record(Simulated(change))

    def test_bridge_and_standby(self):
        last = capture.decode(saved_row(2, 120100, rx=20), 2)
        same = capture.decode(saved_row(3, 120160, rx=20), 3)
        capture._bridge(last, same)
        for key in ("rx", "generation", "crc_errors", "mode2_count", "seq", "cycle", "tick"):
            invalid = dict(same)
            invalid[key] = 0 if key in ("seq", "cycle", "tick") else 1
            with self.subTest(key=key), self.assertRaises(capture.Stop):
                capture._bridge(last, invalid)
        # READY 有资格但没有任何许可，可以认作双下卸力，不可充当 SAFE 前置记录。
        standby = dict(same, ready=True, enabled=True, state=1)
        self.assertTrue(capture.quiet(standby))
        self.assertFalse(capture.idle(standby))

    def test_window_stats_and_missing_cycle(self):
        t = capture.Timeline(True)
        for i in range(50):
            sample = capture.decode(saved_row(i + 1, 4000 + i * 20), i + 1)
            ns = i * 20_000_000
            t.add(sample, ns, ns, ns)
        a = saved_row(51, 5000, motion=True)
        t.add(capture.decode(a, 51), 999_000_000, 1_000_000_000, 1_000_000_000)
        b = saved_row(52, 5020, motion=True)
        b[30] = 9  # 两次提交之间有十个控制周期，少算一拍不能通过。
        with self.assertRaisesRegex(capture.Stop, "力矩拍数"):
            t.add(capture.decode(seal(b), 52), 1_019_000_000, 1_020_000_000, 1_020_000_000)
        for pos, invalid in ((30, 0), (30, 80), (31, 0x40000000), (32, 0), (33, 0x40000000)):
            w = a.copy()
            w[pos] = invalid
            with self.subTest(pos=pos), self.assertRaises(capture.Stop):
                capture.decode(seal(w), 51)

    def test_wrong_elf_before_network(self):
        path = Path(self.tmp.name) / "bad.elf"
        path.write_bytes(b"not an ELF")
        with patch("socket.create_connection") as connect:
            with self.assertRaises((capture.Stop, capture.live.ProbeIOError)):
                capture.layout(path)
            connect.assert_not_called()


if __name__ == "__main__":
    unittest.main()
