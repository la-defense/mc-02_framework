#!/usr/bin/env python3
"""按本次 ELF 地址读取双裸板统计；正常观察不停止内核。

输入为构建交付的 manifest.json。仅 command 子命令写诊断邮箱，不能驱动执行器。
observe 将每次原始读数保存为 JSONL，并检查整个观察段的错误增量与启动编号。
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
from pathlib import Path
import socket
import time

FIELDS = """magic abi role boot_id now_ms loop_count raw_tx raw_rx echo_tx echo_rx
raw_gaps raw_order topic_tx topic_rx topic_crc topic_order topic_stale topic_invalid
topic_unsynced tx_accepted tx_expired tx_errors rx_invalid queue_peak queue_used sync_ok
sync_samples sync_rejected sync_offset_ms last_peer_ms peer_boot_id online permission
permission_revoked command_ack busoff_count max_tec max_rec last_lec hardware_rx_lost
init_error system_clock_hz can_clock_hz reset_flags firmware_tag last_raw_sequence last_echo_sequence last_topic_sequence
bridge_published bridge_rejected bridge_read_sequence bridge_valid
can_submitted can_completed can_failed can_cancelled can_expired
can_frames_accepted can_frames_completed can_frames_aborted can_pending
bridge_tx_submitted bridge_tx_completed bridge_tx_failed
bridge_request_id bridge_request_state bridge_request_accepted bridge_request_completed bridge_request_pending
bridge_last_complete_id bridge_last_complete_frames publish_sequence
rtos_comm_runs rtos_app_runs rtos_switches rtos_idle_runs
rtos_comm_gap_us rtos_app_jitter_us rtos_comm_stack_free rtos_app_stack_free
rtos_min_heap rtos_fault rx_queue_peak rx_queue_overflow rx_dispatch_lag_ms rx_registered
time_frames_rx time_errors time_uncertainty_ms
app_can_submitted app_can_completed app_can_failed app_can_rx app_can_order
app_message_checks app_message_corrupt rtos_publish_sequence""".split()
ERRORS = "raw_gaps raw_order topic_crc topic_order topic_stale topic_invalid topic_unsynced tx_expired tx_errors rx_invalid busoff_count hardware_rx_lost sync_rejected max_tec max_rec bridge_rejected can_failed can_cancelled can_expired can_frames_aborted bridge_tx_failed rtos_fault rx_queue_overflow time_errors app_can_failed app_can_order app_message_corrupt".split()


class Board:
    """连接明确的本地 Tcl 端口；端口背后的探针与 UID 由 OpenOCD 配置核对。"""

    def __init__(self, config: dict):
        self.config = config
        self.fields = FIELDS[:45] if config.get("abi", 3) == 1 else FIELDS[:52] if config.get("abi", 3) == 2 else FIELDS[:72] if config.get("abi", 3) == 3 else FIELDS
        self.socket = socket.create_connection(("127.0.0.1", config["tcl_port"]), 5)
        self.socket.settimeout(5)
        self.last_commands: list[dict] = []

    def rpc(self, command: str) -> str:
        """使用 OpenOCD Tcl 的 0x1a 分隔符，保留原始响应供故障记录。"""
        self.socket.sendall(command.encode("ascii") + b"\x1a")
        data = b""
        while not data.endswith(b"\x1a"):
            block = self.socket.recv(65536)
            if not block:
                raise RuntimeError("OpenOCD closed the connection")
            data += block
        result = data[:-1].decode("utf-8", errors="replace")
        self.last_commands.append({"command": command, "response": result})
        return result

    def read(self) -> dict:
        """ABI3核对复制前后偶数发布号；旧ABI仍连续读取两遍相同才采用。"""
        self.last_commands = []
        command = f'read_memory {self.config["diag_addr"]} 32 {len(self.fields)}'
        for _ in range(10):
            try:
                if self.config.get("abi", 3) >= 3:
                    version_command = f'read_memory {self.config["diag_addr"] + (len(self.fields)-1)*4} 32 1'
                    before = int(self.rpc(version_command), 0)
                    if before & 1:
                        continue
                    second = self.rpc(command)
                    after = int(self.rpc(version_command), 0)
                    matching = before == after and not after & 1 and int(second.split()[-1], 0) == after
                else:
                    first = self.rpc(command)
                    second = self.rpc(command)
                    matching = first == second
            except (ValueError, IndexError) as error:
                self.last_commands.append({"diagnostic_read_retry": True, "reason": str(error)})
                time.sleep(0.02)  # 保留失败原始响应再重读；不复位目标、不把残缺数据当统计。
                continue
            if matching:
                values = [int(v, 0) for v in second.split()]
                if len(values) != len(self.fields):
                    raise RuntimeError(f"Invalid diagnostics: {second}")
                result = dict(zip(self.fields, values))
                if result["sync_offset_ms"] >= 0x80000000:
                    result["sync_offset_ms"] -= 0x100000000
                expected = int(self.config["identity"]["firmware_tag"], 16)
                if (result["magic"], result["abi"], result["role"], result["firmware_tag"]) != (0x42454E43, self.config.get("abi", 2), self.config["role"], expected):
                    raise RuntimeError(f"Wrong firmware identity: {result}")
                if result["init_error"]:
                    raise RuntimeError(f'Board initialization failed: {result["init_error"]}')
                return result
        raise RuntimeError("No matching pair of running memory reads")

    def command(self, opcode: int, argument: int) -> dict:
        """先写内容、最后写请求号；看到确认后才返回，不对内核执行 halt。"""
        before = self.read()
        address = self.config["command_addr"]
        request = (before["command_ack"] + 1) & 0xFFFFFFFF
        self.rpc(f"write_memory {address + 4} 32 {{{opcode} {argument}}}")
        self.rpc(f"write_memory {address} 32 {{{request}}}")
        end = time.monotonic() + 3
        while time.monotonic() < end:
            current = self.read()
            if current["command_ack"] == request:
                return current
            time.sleep(0.05)
        raise RuntimeError("Diagnostic command was not acknowledged")

    def close(self):
        self.socket.close()


def load_boards(path: Path) -> list[Board]:
    """只接受显式 manifest，不扫描或猜测探针顺序。"""
    manifest = json.loads(path.read_text(encoding="utf-8-sig"))
    for config in manifest["boards"]:
        config["abi"] = manifest["abi"]
    return [Board(config) for config in manifest["boards"]]


def sample(boards: list[Board]) -> dict:
    """一条记录保留双方统计、主机时间与实际 Tcl 命令响应。"""
    readings, commands = {}, {}
    for board in boards:
        name = board.config["board"]
        readings[name] = board.read()
        commands[name] = board.last_commands
    return {"utc": dt.datetime.now(dt.timezone.utc).isoformat(), "monotonic": time.monotonic(), "boards": readings, "rpc": commands}


def summary(records: list[dict]) -> dict:
    """跨整个观察段检查；首尾发送与接收差允许统计发布和在途帧造成的小偏差。"""
    first, last = records[0], records[-1]
    problems, changes = [], {}
    for name, start in first["boards"].items():
        end = last["boards"][name]
        delta = {key: (end.get(key, 0) - start.get(key, 0)) & 0xFFFFFFFF for key in ERRORS + ["raw_tx", "raw_rx", "echo_tx", "echo_rx", "topic_tx", "topic_rx", "tx_accepted", "bridge_published"]}
        changes[name] = delta
        previous_ms = start["now_ms"]
        last_progress = first["monotonic"]
        for record in records:
            now = record["boards"][name]
            if not now["online"] or not now["sync_ok"] or now["boot_id"] != start["boot_id"]:
                problems.append(f"{name}: offline, unsynchronized or restarted at {record['utc']}")
            advance = (now["now_ms"] - previous_ms) & 0xFFFFFFFF
            if 0 < advance < 0x80000000:
                last_progress = record["monotonic"]
            elif record["monotonic"] - last_progress > 2:
                problems.append(f"{name}: diagnostics stopped advancing at {record['utc']}")
            previous_ms = now["now_ms"]
            if "can_frames_accepted" in now:
                outstanding = now["can_frames_accepted"] - now["can_frames_completed"] - now["can_frames_aborted"]
                if outstanding != now["can_pending"] or now["bridge_request_completed"] > now["bridge_request_accepted"]:
                    problems.append(f"{name}: hardware completion accounting inconsistent at {record['utc']}")
                if now["bridge_tx_completed"] and now["bridge_last_complete_frames"] != 6:
                    problems.append(f"{name}: completed topic does not contain six completed frames")
            if now.get("abi", 0) >= 4:
                if not now["rx_registered"] or now["rtos_fault"] or min(now["rtos_comm_stack_free"], now["rtos_app_stack_free"]) < 64:
                    problems.append(f"{name}: RTOS/resource failure or insufficient stack margin")
                if not now["time_uncertainty_ms"] or not now["app_message_checks"]:
                    problems.append(f"{name}: no production time or cross-task message evidence")
            if "bridge_valid" in now and (not now["bridge_valid"] or now["bridge_read_sequence"] != now["last_topic_sequence"]):
                problems.append(f"{name}: production subscriber has no matching fresh topic at {record['utc']}")
        problems.extend(f"{name}: {key} +{delta[key]}" for key in ERRORS if delta[key])
        if "bridge_published" in end and not delta["bridge_published"]:
            problems.append(f"{name}: no production bridge publish evidence")
        if end.get("abi", 0) >= 4:
            duration = last["monotonic"]-first["monotonic"]
            application_runs = end["rtos_app_runs"]-start["rtos_app_runs"]
            if duration and not 980 <= application_runs/duration <= 1020:
                problems.append(f"{name}: application task did not sustain its 1kHz average rate")
            if end["app_can_completed"] <= start["app_can_completed"] or end["app_can_rx"] <= start["app_can_rx"]:
                problems.append(f"{name}: no cross-task CAN completion/peer receive evidence")
        if not delta["topic_rx"] or not delta["raw_rx"] or not delta["echo_rx"]:
            problems.append(f"{name}: no peer receive evidence")
    names = list(changes)
    if len(names) == 2:
        a, b = names
        for sender, receiver in ((a, b), (b, a)):
            for sent, received in (("raw_tx", "raw_rx"), ("echo_tx", "echo_rx"), ("topic_tx", "topic_rx")):
                # 两个250ms发布点及主机顺序读取允许最多75个周期帧差；逐帧缺号仍独立检查。
                if abs(changes[sender][sent] - changes[receiver][received]) > 75:
                    problems.append(f"{sender}->{receiver}: mismatched {sent}/{received}")
    retries = sum(bool(command.get("diagnostic_read_retry")) for record in records for commands in record.get("rpc", {}).values() for command in commands)
    return {"diagnostic_read_retries": retries, "duration_s": last["monotonic"] - first["monotonic"], "samples": len(records), "deltas": changes, "problems": problems, "passed": not problems}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("read")
    command = sub.add_parser("command")
    command.add_argument("--role", type=int, choices=(1, 2), required=True)
    command.add_argument("--opcode", type=int, choices=(1, 2, 3), required=True)
    command.add_argument("--argument", type=int, required=True)
    observe = sub.add_parser("observe")
    observe.add_argument("--seconds", type=float, default=600)
    observe.add_argument("--interval", type=float, default=1)
    observe.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    boards = load_boards(args.manifest)
    try:
        if args.action == "read":
            print(json.dumps(sample(boards), indent=2))
        elif args.action == "command":
            target = next(b for b in boards if b.config["role"] == args.role)
            print(json.dumps(target.command(args.opcode, args.argument), indent=2))
        else:
            if args.seconds <= 0 or args.interval <= 0:
                parser.error("seconds and interval must be positive")
            args.output.parent.mkdir(parents=True, exist_ok=True)
            records = []
            with args.output.open("w", encoding="utf-8") as file:
                start = time.monotonic()
                while True:
                    try:
                        current = sample(boards)
                    except Exception as error:
                        failure = {"utc": dt.datetime.now(dt.timezone.utc).isoformat(), "error": repr(error),
                                   "rpc": {b.config["board"]: b.last_commands for b in boards}}
                        args.output.with_suffix(".failure.json").write_text(json.dumps(failure, indent=2), encoding="utf-8")
                        raise
                    records.append(current)
                    file.write(json.dumps(current) + "\n")
                    file.flush()
                    if current["monotonic"] - start >= args.seconds:
                        break
                    time.sleep(args.interval)
            result = summary(records)
            args.output.with_suffix(".summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
            print(json.dumps(result, indent=2))
            return 0 if result["passed"] else 1
    finally:
        for board in boards:
            board.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
