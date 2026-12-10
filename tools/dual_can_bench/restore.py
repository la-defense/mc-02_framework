#!/usr/bin/env python3
"""校验双板原始 Flash 备份，或在明确指定时恢复一块裸板。

默认只读取文件。--test-copy 在额外文件上验证恢复字节，不连接硬件。
--restore 才调用 OpenOCD；配置必须包含本次确认的探针序号和 UID 检查。
本脚本不写选项字节，不解除读保护，不依赖自动探测。
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

EXPECTED = {
    "dji-c-f407": ("507211307360", "ba790f5624fdbee12b533a66eea0c4c7a77978c77214d21a35fd9db6d5e1ec0b", "0x1fff7a10", "0x0053003e 0x4d31500c 0x20323235", "stm32f4x.cfg"),
    "mc02-h723": ("5626382032", "6160903981781ecb9e0506c76a9588be1426089164471de692dfdeef8ed7e895", "0x1ff1e800", "0x002a000a 0x32335111 0x32373837", "stm32h7x.cfg"),
}


def validate(directory: Path, board: str) -> tuple[Path, dict]:
    """双次独立备份均须与固定 SHA256 相同，长度须为实测的 1MiB。"""
    manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8-sig"))
    record = next(item for item in manifest["boards"] if item["board"] == board)
    serial, digest, *_ = EXPECTED[board]
    if record["serial"] != serial or record["sha256"] != digest:
        raise ValueError("Backup manifest differs from the verified device")
    for key in ("file", "verification_file"):
        path = (directory / record[key]).resolve()
        if path.parent != directory.resolve():
            raise ValueError("Backup must be in the selected directory")
        if path.stat().st_size != 1048576 or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Invalid backup: {path}")
    return directory / record["file"], record


def restore_command(executable: Path, config: Path, image: Path, board: str) -> list[str]:
    """要求固定探针、UID 比较和正确芯片配置，随后才生成完整恢复命令。"""
    serial, _, uid_address, uid_words, target = EXPECTED[board]
    text = config.read_text(encoding="utf-8-sig")
    for required in (f"adapter serial {serial}", uid_address, uid_words, target, 'error "Device UID mismatch; refusing this target"'):
        if required not in text:
            raise ValueError(f"Missing device check in config: {required}")
    # program 对完整 1MiB 备份逐扇区擦写；verify 成功才复位。不会执行 mass_erase。
    return [str(executable), "-f", str(config), "-c", f"program {{{image.resolve().as_posix()}}} 0x08000000 verify reset exit"]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backups", type=Path, required=True)
    parser.add_argument("--board", choices=EXPECTED, required=True)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--test-copy", type=Path, help="必须不存在的额外文件；保留校验后的完整恢复副本")
    action.add_argument("--restore", action="store_true", help="实际擦写指定裸板，替换当前测试固件")
    parser.add_argument("--current-image", type=Path, help="文件演练时先复制当前1MiB回读镜像，再在额外副本内恢复原字节")
    parser.add_argument("--openocd", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--confirm-serial", help="实际恢复时须逐字匹配探针序列号")
    args = parser.parse_args()
    image, record = validate(args.backups, args.board)
    if args.test_copy:
        if args.test_copy.exists() or args.test_copy.resolve() == image.resolve():
            parser.error("test-copy must be a new additional path")
        args.test_copy.parent.mkdir(parents=True, exist_ok=True)
        if args.current_image:
            if args.current_image.stat().st_size != 1048576:
                parser.error("current-image must be a complete 1MiB readback")
            shutil.copyfile(args.current_image, args.test_copy)
            print(f"Before recovery (additional current-image copy): {hashlib.sha256(args.test_copy.read_bytes()).hexdigest()}")
        shutil.copyfile(image, args.test_copy)
        if hashlib.sha256(args.test_copy.read_bytes()).hexdigest() != record["sha256"]:
            raise ValueError("Restored file copy does not match")
        print(f"File-copy recovery verified (no hardware write): {args.test_copy}")
    elif args.restore:
        if args.confirm_serial != record["serial"] or not args.openocd or not args.config:
            parser.error("restore requires openocd, config and matching confirm-serial")
        command = restore_command(args.openocd, args.config, image, args.board)
        print(json.dumps({"command": command}, ensure_ascii=False), flush=True)
        result = subprocess.run(command, capture_output=True, text=True, timeout=240)
        raw = result.stdout + result.stderr
        log = args.backups / f"restore-{args.board}.log"
        log.write_text(raw, encoding="utf-8")
        print(raw)
        if result.returncode or "** Verified OK **" not in raw:
            raise RuntimeError(f"Restore not verified; keep board bare and inspect {log}")
    else:
        print(f"Backup verified; no hardware accessed: {args.board} {record['sha256']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
