#!/usr/bin/env python3
"""在无执行器的双裸板上注入停发、坏消息、复位和单独停核。

所有阶段保存实际 Tcl 命令和两端统计；故障阶段不得混入连续通信统计。
物理拔线不由本脚本代替，需现场人员按观察阶段配合。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
from observe import load_boards, sample


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    boards = load_boards(args.manifest)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    nonce = 100
    failures = []
    with args.output.open("w", encoding="utf-8") as file:
        def record(phase, **extra):
            data = dict(phase=phase, **sample(boards), **extra)
            file.write(json.dumps(data) + "\n")
            file.flush()
            return data["boards"]

        def command(board, opcode, argument):
            response = board.command(opcode, argument)
            record("command", role=board.config["role"], opcode=opcode, argument=argument, acknowledged=response["command_ack"])

        def check(condition, message):
            if not condition:
                failures.append(message)
                record("failed", message=message)
                raise RuntimeError(message)

        def arm():
            nonlocal nonce
            nonce += 1
            for board in boards:
                command(board, 2, nonce)
            time.sleep(0.25)
            current = record("armed")
            check(all(v["permission"] for v in current.values()), "Fresh nonce did not arm both simulated permissions")

        def recovered(phase):
            current = record(phase)
            check(all(v["online"] and v["sync_ok"] for v in current.values()), f"{phase}: link not recovered")
            check(all(not v["permission"] for v in current.values()), f"{phase}: old permission survived")
            return current

        try:
            current = record("start")
            check(all(v["online"] for v in current.values()), "Begin only with a healthy link")
            for board in boards:
                arm()
                command(board, 1, 1)
                time.sleep(0.5)
                current = record("paused", role=board.config["role"])
                check(all(not v["permission"] for v in current.values()), "One-way pause did not revoke both permissions")
                command(board, 1, 0)
                time.sleep(1)
                recovered("pause_recovered_without_rearm")
            for sender in boards:
                receiver = next(b for b in boards if b is not sender)
                name = receiver.config["board"]
                for kind, field in ((1, "topic_stale"), (2, "topic_order"), (3, "topic_order"), (4, "topic_crc"), (5, "topic_order")):
                    before = record("injection_before", sender=sender.config["board"], kind=kind)
                    command(sender, 3, kind)
                    time.sleep(0.2)
                    after = record("injection_after", sender=sender.config["board"], kind=kind)
                    check(after[name][field] > before[name][field], f"Injection {kind} did not increment {name}/{field}")
                    check(after[name]["online"], "Normal traffic did not recover after injection")
            for board in boards:
                arm()
                before = record("reset_before", role=board.config["role"])
                response = board.rpc("reset run")
                file.write(json.dumps(dict(phase="reset_command", role=board.config["role"], command="reset run", response=response)) + "\n")
                time.sleep(0.4)
                current = record("reset_waiting")
                check(all(not v["permission"] for v in current.values()), "Reset did not revoke simulated permissions")
                time.sleep(4)
                current = recovered("reset_recovered_without_rearm")
                name = board.config["board"]
                check(current[name]["boot_id"] != before[name]["boot_id"], "Boot identifier did not change after reset")
            # 停核只在单独阶段执行；恢复后先撤销许可，积压帧仍须检查来源时刻。
            for board in boards:
                arm()
                response = board.rpc("halt")
                file.write(json.dumps(dict(phase="halt_command", role=board.config["role"], command="halt", response=response)) + "\n")
                time.sleep(1)
                peer = next(b for b in boards if b is not board)
                peer_state = peer.read()
                check(not peer_state["permission"], "Peer kept permission while other core halted")
                response = board.rpc("resume")
                file.write(json.dumps(dict(phase="resume_command", role=board.config["role"], command="resume", response=response)) + "\n")
                time.sleep(1)
                recovered("halt_recovered_without_rearm")
            record("finished", passed=True)
        finally:
            # 异常路径也尽量恢复主循环及发送，不遗留一个人为停核或停发的板。
            for board in boards:
                try:
                    board.rpc("resume")
                    board.command(1, 0)
                finally:
                    board.close()
    result = {"passed": not failures, "failures": failures, "physical_disconnect": "not performed by this script"}
    args.output.with_suffix(".summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if not failures else 1


if __name__ == "__main__":
    raise SystemExit(main())
