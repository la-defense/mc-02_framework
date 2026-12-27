"""检查冻结记录的读取按连接限量，并在错误后停止。"""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
import capture_attitude_trace_live as trace


class FrozenTraceReadTests(unittest.TestCase):
    def test_full_slot_has_a_separate_deadline_for_each_bounded_block(self):
        base = trace.DTCM_BOUNDS[0]
        count = trace.TRACE_SAMPLE_WORDS * trace.TRACE_SAMPLES_PER_SLOT
        calls = []

        def read(addresses, host, port, timeout, fields, bounds):
            # 底层期限覆盖整条连接；每次总字数须受限，不能只限制单条命令。
            self.assertLessEqual(sum(field.count for field in fields.values()), 128)
            self.assertEqual((host, port, timeout, bounds), ("127.0.0.1", 4444, 5.0, trace.DTCM_BOUNDS))
            key = next(iter(fields))
            first = (addresses[key] - base) // 4
            calls.append((first, fields[key].count))
            return {key: list(range(first, first + fields[key].count))}

        with patch.object(trace.live, "read_snapshot", side_effect=read):
            result = trace._read_words(base, count, "127.0.0.1", 4444, 5.0)
        self.assertEqual(result, list(range(count))) # 全记录无缺字、重字或块顺序变化。
        self.assertEqual(len(calls), (count + 127) // 128)

    def test_transport_failure_stops_without_retrying_or_reading_later_blocks(self):
        responses = [{"block_000": list(range(128))}, trace.live.ProbeIOError("timeout")]
        with patch.object(trace.live, "read_snapshot", side_effect=responses) as read:
            with self.assertRaisesRegex(trace.live.ProbeIOError, "timeout"):
                trace._read_words(trace.DTCM_BOUNDS[0], 1024, "127.0.0.1", 4444, 5.0)
        self.assertEqual(read.call_count, 2)


if __name__ == "__main__":
    unittest.main()
