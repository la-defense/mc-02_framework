"""双板观察器的判断测试；不访问探针或硬件。"""
import importlib.util
from pathlib import Path
import unittest

PATH = Path(__file__).resolve().parents[2] / "tools/dual_can_bench/observe.py"
SPEC = importlib.util.spec_from_file_location("dual_can_observe", PATH)
observer = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(observer)


class ObserveTests(unittest.TestCase):
    def records(self):
        """两端对应发送与接收，构造 601 秒无错误的记录。"""
        def board(value):
            result = dict.fromkeys(observer.FIELDS, 0)
            result.update(boot_id=1, online=1, sync_ok=1, now_ms=value*10, raw_tx=value, raw_rx=value,
                          echo_tx=value, echo_rx=value, topic_tx=value, topic_rx=value, bridge_published=value)
            result["bridge_valid"] = 1
            return result
        return [dict(utc="start", monotonic=0, boards={"a": board(0), "b": board(0)}),
                dict(utc="end", monotonic=601, boards={"a": board(60100), "b": board(60100)})]

    def test_healthy(self):
        self.assertTrue(observer.summary(self.records())["passed"])

    def test_error_delta(self):
        records = self.records()
        records[-1]["boards"]["a"]["raw_gaps"] = 1
        self.assertFalse(observer.summary(records)["passed"])

    def test_restart(self):
        records = self.records()
        records[-1]["boards"]["a"]["boot_id"] = 2
        self.assertFalse(observer.summary(records)["passed"])

    def test_receive_mismatch(self):
        records = self.records()
        records[-1]["boards"]["a"]["raw_rx"] -= 100
        self.assertFalse(observer.summary(records)["passed"])

    def test_frozen_diagnostics(self):
        records = self.records()
        records[-1]["boards"]["a"]["now_ms"] = 0
        self.assertFalse(observer.summary(records)["passed"])

    def test_missing_subscriber_read(self):
        records = self.records()
        records[-1]["boards"]["a"]["bridge_valid"] = 0
        self.assertFalse(observer.summary(records)["passed"])


if __name__ == "__main__":
    unittest.main()
