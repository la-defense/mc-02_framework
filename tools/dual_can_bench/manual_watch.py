#!/usr/bin/env python3
"""观察人工 CAN 断开/恢复；不执行停发、复位或自动重新使能。

仅在两板裸板、现场人员准备好时运行。现场人员保持供电、SWD、共地不动，
只断开两板之间的 CAN 连接，等待 3～5 秒再接回。记录须与现场确认一起使用。
"""
import argparse
import json
from pathlib import Path
import time
from observe import load_boards, sample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=180)
    args = parser.parse_args()
    boards = load_boards(args.manifest)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lost = revoked = False
    recovered_at = None
    errors = []
    try:
        with args.output.open("w", encoding="utf-8") as file:
            start = time.monotonic()
            while time.monotonic()-start < args.seconds:
                record = sample(boards)
                file.write(json.dumps(record)+"\n")
                file.flush()
                states = list(record["boards"].values())
                if not all(v["online"] for v in states):
                    lost = True
                    revoked |= all(not v["permission"] for v in states)
                if lost and all(v["online"] for v in states):
                    if any(v["permission"] for v in states):
                        errors.append("Permission returned without a new nonce")
                    if recovered_at is None:
                        recovered_at = time.monotonic()
                    if time.monotonic()-recovered_at >= 5:
                        break
                else:
                    recovered_at = None
                time.sleep(0.25)
    finally:
        for board in boards:
            board.close()
    result = dict(link_loss_observed=lost, both_permissions_revoked=revoked,
                  recovered_without_rearm=recovered_at is not None, errors=errors,
                  requires_human_confirmation=True)
    args.output.with_suffix(".summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if lost and revoked and recovered_at and not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
