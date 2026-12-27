"""用内存里的 SPR2 行检验 MC02-0212 专用记录。测试不启动 OpenOCD，也不下发 SP 帧。"""

from datetime import datetime, timedelta, timezone
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from .test_sentry_pitch_capture import Simulated, capture, dual_down_ready, saved_row, seal
else:
    from test_sentry_pitch_capture import Simulated, capture, dual_down_ready, saved_row, seal
if __package__:
    from .test_sentry_pitch_pairs import sample
else:
    from test_sentry_pitch_pairs import sample
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools/sentry_vision"))
import sentry_pitch_pairs as pairs


BID = "8ef2914abbd8030f48dee4defb581536cc1d5836"
SHA = "24a4bd80aa9c968b8764c222c8fa6882fe49b4e475b9c0b8ef37170248b3b7ef"
IDENTITY = {"build_id": BID, "sha256": SHA}


def tracking_row(i, raw):
    """先双下，再观察两次相同的模式 2 和一次释放。接收计数必须区分重复请求。"""
    d = sample(i, raw)
    if not d[7] & (1 << 10):
        tag = d[8] & 65535
        d = dual_down_ready(d)
        d[8] |= tag
    if d[3]:
        d[6] = min(d[3], 2)  # 释放不会增加模式 2 计数。
    if d[8] & (1 << 16):
        d[8] += 1 << 16  # 将测试行的模式位由 1 改为 2，并重新计算行校验。
    return seal(d)


class TrackingTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        self.dest = self.home / "run"
        self.before = self.home / "standby"
        # 现场仍用完整 120 秒；短窗口覆盖首秒停机、接管与最后的卸力。
        short = patch.object(capture, "WINDOW_MS", 1280)
        short.start()
        self.addCleanup(short.stop)
        self.guard = capture.decode(dual_down_ready(saved_row(4, 800)), 4)

    def record(self, change=tracking_row, *, bid=BID, sha=SHA, prior=None):
        sim = Simulated(change)
        return capture.collect(self.dest, sim, bid, elf_sha=sha, tracking_0212=True, passive=True,
                               prior=prior or self.guard, notify=lambda _: None, clock=sim.clock, pause=lambda _: None)

    def test_two_is_tracking_only_for_identified_image(self):
        with patch("socket.create_connection") as connect:
            result = self.record()
            self.assertEqual(result["outcome"], "tracking_0212_complete")
            self.assertEqual(result["mode2_updates"], 4)
            self.assertEqual(result["last"]["mode2_count"], 2)
            self.assertIsNone(result["stop_row"])
            self.assertEqual(capture.audit(self.dest), result)
            connect.assert_not_called()

    def test_reject_other_identity_before_first_read(self):
        with self.assertRaises(capture.Stop):
            self.record(bid="61be44e0e984c983f2d4ba06cb41178b671d5753")
        with self.assertRaises(capture.Stop):
            self.record(sha="3" * 64)
        with self.assertRaises(capture.Stop):
            self.record(prior=capture.decode(saved_row(4, 800), 4))
        self.assertFalse(self.dest.exists())

    def test_old_entry_keeps_mode_2_alarm_even_with_new_image(self):
        def change(i, raw):
            return tracking_row(i, raw) if i > 50 else raw

        sim = Simulated(change)
        with self.assertRaisesRegex(capture.Stop, "禁火告警"):
            capture.collect(self.dest, sim, BID, passive=True, elf_sha=SHA, clock=sim.clock,
                            notify=lambda _: None, pause=lambda _: None)
        self.assertEqual(capture.check_stop_tail(self.dest)["outcome"], "failed")

    def test_bad_controls_always_stop_and_keep_raw(self):
        def replace(i, w):
            w = tracking_row(i, w)
            if i == at:
                w[key] ^= bit
            return seal(w)

        # 发射许可、摩擦轮、射击请求、拨弹、告警、故障、错误累计数、离开行程和首秒运动。
        for index, (key, bit, at) in enumerate([(8, 1 << 26, 51), (7, 1 << 13, 51), (7, 1 << 12, 51),
                                                (24, 0x3F800000, 51), (29, 1, 51), (9, 2, 51),
                                                (6, 1, 51), (15, 0xC0200000 ^ 0x41D00000, 52),
                                                (8, 1 << 24, 32), (7, 2, 32), (5, 1, 51),
                                                (8, 1 << 18, 51)]):
            self.dest = self.home / str(index)
            with self.subTest(word=key, bit=bit), self.assertRaises(capture.Stop):
                self.record(replace)
            self.assertEqual(capture.check_raw(self.dest)["raw_rows"], at + 1)
            with self.assertRaises(capture.Stop):
                capture.audit(self.dest)

    def test_only_a_recent_unbroken_standby_can_precede_tracking(self):
        sim = Simulated(lambda _, raw: dual_down_ready(raw))
        standby = capture.collect(self.before, sim, BID, standby=True, elf_sha=SHA, clock=sim.clock,
                                  notify=lambda _: None, pause=lambda _: None)
        self.assertEqual(capture.previous_tracking(self.before, IDENTITY), standby["last"])
        with self.assertRaises(capture.Stop):
            capture.previous_idle(self.before, IDENTITY)
        meta = self.before / "summary.json"
        old = datetime.now(timezone.utc) - timedelta(minutes=31)
        for key, bad in [("ended_utc", old.isoformat()), ("elf_sha256", "a" * 64), ("reader_sha256", "1" * 64),
                         ("build_id", "1" * 40), ("outcome", "idle_ok"), ("raw_sha256", "a" * 64)]:
            meta.write_text(json.dumps(dict(standby, **{key: bad})), encoding="utf8")
            with self.subTest(key=key), self.assertRaises(capture.Stop):
                capture.previous_tracking(self.before, IDENTITY)

    def test_two_first_row_stops_do_not_start_a_window(self):
        """复现两次待命首行：双下但仰角过大；角度正常但已双中。两次都保留原始字。"""
        high = dual_down_ready(saved_row(77, 1000))
        high[15] = 0x41355000  # 约 +11.33°，超出待命的 ±8°。
        middle = saved_row(77, 1000, motion=True)
        for key, row, reason in (("tilted", seal(high), "水平附近"), ("manual", middle, "档位、许可或输入")):
            folder = self.home / key
            messages = []
            sim = Simulated(lambda _i, _w: row)
            with self.subTest(key=key), self.assertRaisesRegex(capture.Stop, reason):
                capture.collect(folder, sim, BID, standby=True, elf_sha=SHA, clock=sim.clock,
                                notify=messages.append, pause=lambda _: None)
            self.assertEqual(sim.calls, 1)
            self.assertTrue(any(m.startswith("STOP_NOW") for m in messages))
            raw = capture.check_raw(folder)
            self.assertEqual((raw["raw_rows"], raw["invalid_rows"], raw["source_outcome"]), (1, 0, "failed"))
            self.assertEqual(json.loads((folder / "raw.jsonl").read_bytes())["raw"], row)
            with self.assertRaises(capture.Stop):
                capture.previous_tracking(folder, IDENTITY)

    def test_latest_standby_only_no_mock_or_older_session(self):
        """模拟数据即使记录完整，也不能作接入依据。新目录未写完时不能退回旧记录。"""
        site = self.home / "build" / "sentry-pitch"
        first = site / "20261221T114632-829666Z"
        second = site / "20261221T114708-700106Z"
        sim = Simulated(lambda _, raw: dual_down_ready(raw))
        result = capture.collect(first, sim, BID, standby=True, elf_sha=SHA, clock=sim.clock,
                                 notify=lambda _: None, pause=lambda _: None)
        with patch.object(capture, "ROOT", self.home), patch("socket.create_connection") as connect:
            self.assertEqual(capture.previous_tracking(first, IDENTITY), result["last"])  # 离线复核通过。
            with self.assertRaisesRegex(capture.Stop, "实测来源"):
                capture.site_standby(first, IDENTITY)
            # 只在单元测试里替换汇总读取，检验首选目录及时间顺序，不改原始文件。
            with patch.object(capture, "audit", return_value=dict(result, probe_read=True)):
                self.assertEqual(capture.site_standby(first, IDENTITY), result["last"])
                second.mkdir()
                with self.assertRaisesRegex(capture.Stop, "最近一次"):
                    capture.site_standby(first, IDENTITY)
                with self.assertRaisesRegex(capture.Stop, "最近一次"):
                    capture.site_standby(self.home / second.name, IDENTITY)
            connect.assert_not_called()

    def test_mock_standby_rejected_before_connection(self):
        """从命令行传入通过离线复核的模拟记录，也要在构造探针连接前拒绝。"""
        base = self.home / "build" / "sentry-pitch" / "20261221T114632-829666Z"
        sim = Simulated(lambda _, raw: dual_down_ready(raw))
        capture.collect(base, sim, BID, standby=True, elf_sha=SHA, clock=sim.clock,
                        notify=lambda _: None, pause=lambda _: None)
        with patch.object(capture, "ROOT", self.home), patch.object(capture, "installed", return_value=IDENTITY), \
                patch.object(capture, "tracking_image"), patch.object(capture, "Channel") as channel, \
                patch("sys.argv", ["capture", "--track-0212-after", str(base)]):
            channel.side_effect = AssertionError("不应连接")
            with self.assertRaisesRegex(capture.Stop, "实测来源"):
                capture.main()
            channel.assert_not_called()

    def test_identity_gate_checks_manifest_before_network(self):
        # 即使测试探针能提供正确的身份，历史清单、未校验、发射驱动任一项不符也不能打开连接。
        app = self.home / "unused.elf"
        flash = dict(verified=True, reset=True, build_id=BID, elf_sha256=SHA, openocd_exit_code=0)
        manifest = dict(build_id=BID, ticket="MC02-0212", build_role="integrated_trk", flashed=True,
                        shooter=dict(compiled=False, manual_enabled=False, vision_enabled=False),
                        downlink=dict(mode_1="tracking-only", mode_2="tracking-only"), last_flash=flash)
        meta = self.home / "manifest.json"
        for change in [dict(shooter={}), dict(shooter=dict(manifest["shooter"], manual_enabled=True)),
                       dict(ticket="MC02-0207"), dict(last_flash=dict(flash, reset=False)),
                       dict(downlink=dict(mode_1="tracking-only")), dict(flashed=False),
                       dict(build_role="integrated_vis")]:
            meta.write_text(json.dumps(dict(manifest, **change)), encoding="utf8")
            with self.subTest(change=change), patch.object(capture, "APP", app), \
                    patch.object(capture, "installed", return_value=IDENTITY), \
                    patch("sys.argv",
                                 ["capture", "--track-0212-after", str(self.before)]), \
                    patch("socket.create_connection") as connect:
                with self.assertRaisesRegex(capture.Stop, "只跟踪清单"):
                    capture.main()
                connect.assert_not_called()

    def test_tracker_rejects_activity_between_the_two_runs(self):
        with self.assertRaisesRegex(capture.Stop, "空窗"):
            self.record(prior=dict(self.guard, generation=7))

    def test_legacy_standby_cannot_be_relabelled_as_movement(self):
        with self.assertRaises(capture.Stop):
            self.record(lambda i, w: dual_down_ready(w))
        with self.assertRaises(capture.Stop):
            capture.audit(self.dest)

    def test_same_session_pitch_rate_comes_from_tx_only(self):
        self.record()
        log = self.home / "upper.log"
        dest = self.home / "paired"
        # 同一个目标发两次；模式 0 虽有数值，速度与位置都不能按零目标处理。
        tx = ("[2026-12-21 15:02:00.011] [Gimbal][TX] head=SP mode=2 pitch=0.05235988 "
              "pitch_vel=-0.1 pitch_acc=0.01 crc16=0xD111\n")
        text = tx + tx.replace(".011", ".091") + (
            "[2026-12-21 15:02:00.112] [Gimbal][TX] head=SP mode=0 pitch=0 pitch_vel=0 pitch_acc=0 crc16=0xD222\n")
        log.write_text(text, encoding="utf8")
        with self.assertRaises(capture.Stop):
            list(pairs.read_tx(log))  # 旧版离线入口仍禁止模式 2。
        for bad in (text.replace("pitch_vel=-0.1", "pitch_vel=nan"), text.replace("D222", "D223"),
                    text.replace("pitch_vel=-0.1", "pitch_vel=-0.1 pitch_vel=-0.1"), text.split("\n", 1)[1]):
            log.write_text(bad, encoding="utf8")
            with self.assertRaises(capture.Stop):
                pairs.match(self.dest, log, dest)
            self.assertFalse(dest.exists())
        log.write_text(text, encoding="utf8")
        result = pairs.match(self.dest, log, dest)
        self.assertEqual(result["matched"], 3)
        with (dest / "pitch.csv").open(encoding="utf-8-sig") as stream:
            rows = list(csv.DictReader(stream))
        points = [r for r in rows if r["visual_pair"] == "True"]
        self.assertEqual(len(points), 4)
        self.assertAlmostEqual(float(points[0]["requested_rate_dps"]), 5.72957795)
        self.assertAlmostEqual(float(points[0]["requested_accel_dps2"]), -0.572957795)
        self.assertAlmostEqual(float(points[0]["rate_dps"]), 0.25)
        self.assertTrue(all(r["requested_rate_dps"] == "" for r in rows if r["mode"] == "0"))
