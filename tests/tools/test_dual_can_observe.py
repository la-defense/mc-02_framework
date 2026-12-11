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

    def test_hardware_accounting_mismatch(self):
        records = self.records()
        records[-1]["boards"]["a"].update(can_frames_accepted=1, can_frames_completed=1, can_pending=1)
        self.assertFalse(observer.summary(records)["passed"])

    def board_with_replies(self, prefix, abi=3):
        """不连接网络，构造真实解析器会读取的版本号和完整内存块。"""
        board = observer.Board.__new__(observer.Board)
        board.config = dict(abi=abi, role=1, diag_addr=0x20000000, identity=dict(firmware_tag="00000123"))
        board.fields = observer.FIELDS[:72] if abi == 3 else observer.FIELDS
        values = dict.fromkeys(board.fields, 0)
        values.update(magic=0x42454e43, abi=abi, role=1, firmware_tag=0x123, publish_sequence=4, rtos_publish_sequence=4)
        block = " ".join(hex(values[key]) for key in board.fields)
        replies = iter([item.replace("BLOCK", block) for item in prefix])
        board.rpc = lambda _: next(replies)
        return board

    def test_api3_retries_changed_publish_version(self):
        board = self.board_with_replies(["2", "BLOCK", "4", "4", "BLOCK", "4"])
        self.assertEqual(board.read()["publish_sequence"], 4)

    def test_api3_rejects_odd_publish_version(self):
        board = self.board_with_replies(["3", "4", "BLOCK", "4"])
        self.assertEqual(board.read()["publish_sequence"], 4)

    def test_api4_uses_extended_trailer(self):
        board = self.board_with_replies(["4", "BLOCK", "4"], abi=4)
        self.assertEqual(board.read()["rtos_publish_sequence"], 4)
        self.assertEqual(len(board.fields), 97)

    def test_failed_dap_memory_read_is_recorded_and_retried(self):
        board = self.board_with_replies(["failed to read memory", "4", "BLOCK", "4"], abi=4)
        self.assertEqual(board.read()["rtos_publish_sequence"], 4)
        self.assertTrue(any(item.get("diagnostic_read_retry") for item in board.last_commands))

    def test_rtos_resource_failure_rejected(self):
        records = self.records()
        for record in records:
            for state in record["boards"].values():
                state.update(abi=4, rx_registered=0)
        self.assertFalse(observer.summary(records)["passed"])


if __name__ == "__main__":
    unittest.main()
