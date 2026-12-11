#!/usr/bin/env python3
"""记录指定裸板的一至两次人工冷启动；允许目标掉电时SWD读取暂时失败。

只观察，不自动复位或重新使能。断电动作由现场人员执行。
必须同时检查上电复位标志；时钟倒退本身不能证明电源已切断。
"""
import argparse
import datetime
import json
from pathlib import Path
import time
from observe import Board


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--role", type=int, choices=(1, 2), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cycles", type=int, choices=(1, 2), default=2)
    parser.add_argument("--seconds", type=float, default=180)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8-sig"))
    configs = manifest["boards"]
    clients, last, events = {}, {}, []
    survivor_boot = None
    survivor_restarted = False
    survivor_revoked = False
    recovered_at = None
    errors = []
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        with args.output.open("w", encoding="utf-8") as file:
            start = time.monotonic()
            while time.monotonic()-start < args.seconds:
                row = dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(), monotonic=time.monotonic(), boards={}, errors={})
                for config in configs:
                    name = config["board"]
                    try:
                        if name not in clients:
                            config["abi"] = manifest["abi"]
                            clients[name] = Board(config)
                            clients[name].socket.settimeout(1)
                        state = clients[name].read()
                        row["boards"][name] = state
                        if config["role"] == args.role:
                            previous = last.get(name)
                            if previous and (state["boot_id"] != previous["boot_id"] or ((state["now_ms"]-previous["now_ms"]) & 0xFFFFFFFF) >= 0x80000000):
                                events.append(dict(utc=row["utc"], before_boot=previous["boot_id"], after_boot=state["boot_id"], reset_flags=state["reset_flags"], permission=state["permission"]))
                                recovered_at = None
                            last[name] = state
                        else:
                            if survivor_boot is None:
                                survivor_boot = state["boot_id"]
                            survivor_restarted |= state["boot_id"] != survivor_boot
                            survivor_revoked |= not state["permission"] and not state["online"]
                    except (OSError, ValueError, RuntimeError) as exc:
                        row["errors"][name] = str(exc)
                        if name in clients:
                            clients.pop(name).close() # 下次独立重连，不把旧socket残余响应当作新读数。
                file.write(json.dumps(row)+"\n")
                file.flush()
                if len(events) >= args.cycles and len(row["boards"]) == 2 and all(v["online"] and v["bridge_valid"] for v in row["boards"].values()):
                    if any(v["permission"] for v in row["boards"].values()):
                        errors.append("Permission recovered without new nonce")
                    if recovered_at is None:
                        recovered_at = time.monotonic()
                    if time.monotonic()-recovered_at > 5:
                        break
                else:
                    recovered_at = None
                time.sleep(0.25)
    finally:
        for board in clients.values():
            board.close()
    # F407 PORRSTF在bit27；H723 PORRSTF在bit23，均来自各板厂商设备头。
    por_mask = (1 << 23) if args.role == 1 else (1 << 27)
    por_seen = len(events) >= args.cycles and all(e["reset_flags"] & por_mask for e in events)
    repeated = any(e["before_boot"] == e["after_boot"] for e in events) or any(a["after_boot"] == b["after_boot"] for a, b in zip(events, events[1:]))
    result = dict(role=args.role, events=events, power_on_reset_observed=por_seen,
                  repeated_boot_id_observed=repeated, survivor_restarted=survivor_restarted,
                  survivor_revoked=survivor_revoked, recovered_without_rearm=recovered_at is not None,
                  errors=errors, passed=bool(por_seen and repeated and survivor_revoked and not survivor_restarted and recovered_at and not errors))
    args.output.with_suffix(".summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
