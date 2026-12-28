#!/usr/bin/env python3
"""只读检查产品身份、活动配置和已归档固件，不编译、不烧录也不改写 Git。

用法：python3 tools/workflow/check_product_layout.py --root .
读取 vehicle/product.json，不依赖当前分支名，因此标签和 detached HEAD 也能检查。
已有 firmware/latest/manifest.json 时检查文件大小、SHA-256 和源码提交祖先关系。
--skip-git 仅供无 Git 的测试样本使用；它不跳过产品和文件检查。
Build ID 只检查字段格式，不能代替 ELF 解码或板上身份核对。成功退出 0，错误退出 1。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path

from branch_policy import TARGETS, canonical

# 产品、角色和板型分别校验。空板型表示尚无已确认的板卡，不借用 MC-02。
PRODUCTS = {
    "main": ("framework", "none", None),
    "sentry-vision": ("sentinel", "single", "mc02"),
    "sentry-导航分支": ("sentinel", "single", "mc02"),
    "infantry-gimbal": ("infantry", "gimbal", "rm-c"),
    "infantry-chassis": ("infantry", "chassis", None),
    "Mecanum-Infantry": ("mecanum", "single", "rm-c"),
}
SENTINEL_FILES = (
    "sentinel_config.c", "sentinel_config.h", "sentinel_build.cmake", "vehicle_motor_map.h",
    "sentinel_chassis_config.c", "sentinel_chassis_config.h", "sentinel_motor_ids.h",
    "gimbal_input.c", "vehicle_input_limits.h", "imu_mount.c",
)


def _read_object(path: Path) -> dict:
    """读取 UTF-8 JSON 对象；错误由调用方转换为检查结果。"""
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict):
        raise ValueError("JSON 顶层必须是对象")
    return data


def _inside(path: Path, parent: Path) -> bool:
    """解析符号链接后确认路径仍在指定目录中，不能借链接读取仓库外的产物。"""
    try:
        return path.resolve().is_relative_to(parent.resolve())
    except (OSError, RuntimeError, ValueError):
        return False


def _sha256(path: Path) -> str:
    """分块读取文件，避免把 ELF 和 map 一次全部载入内存。"""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def check(root: Path, *, skip_git: bool = False, identity_only: bool = False) -> list[str]:
    """返回所有已发现错误；只读取 root 中的元数据、产物和 Git 提交关系。"""
    root = root.resolve()
    errors: list[str] = []
    product_path = root / "vehicle/product.json"
    if not _inside(product_path, root) or product_path.resolve() != product_path:
        return ["vehicle/product.json 不得使用链接或指向仓库外"]
    try:
        product = _read_object(product_path)
    except (OSError, UnicodeError, ValueError) as exc:
        return [f"无法读取 vehicle/product.json：{exc}"]

    # 不接受旧目录、产品别名、字符串布尔值和同一属性的两种叫法。
    if (root / "repository" / "product.json").exists():
        errors.append("不能同时保留旧产品声明")
    if type(product.get("schema_version")) is not int or product["schema_version"] != 2:
        errors.append("产品声明 schema_version 必须为整数 2")
    if "board_role" in product:
        errors.append("请将角色只写在 role 字段，不能重复声明 board_role")
    branch = product.get("branch")
    if not isinstance(branch, str) or branch not in PRODUCTS:
        errors.append("branch 必须是 " + "、".join(PRODUCTS))
    else:
        name, role, board = PRODUCTS[branch]
        expected = {"product": name, "role": role, "board": board,
                    "kind": "framework" if name == "framework" else "vehicle"}
        for key, value in expected.items():
            if key not in product or product[key] != value:
                errors.append(f"{branch} 的 {key} 必须是 {value!r}")
        if product.get("configured") is not (branch in TARGETS):
            errors.append(f"{branch} 与已支持的交付范围不符")
    configured = product.get("configured")
    if not isinstance(configured, bool):
        errors.append("configured 必须是 JSON 布尔值")
    preset = product.get("firmware_preset")
    if "firmware_preset" not in product:
        errors.append("缺少 firmware_preset 字段")
    elif configured is False and preset is not None:
        errors.append("未配置产品的 firmware_preset 必须是 null")
    elif configured is True and (not isinstance(preset, str) or not preset.strip()):
        errors.append("已配置产品必须填写非空 firmware_preset")

    if isinstance(branch, str) and configured is True:
        target = TARGETS.get(canonical(branch))
        if not target or target.preset != preset:
            errors.append("已配置的产品与其交付预设不匹配")

    sentinel = root / "vehicle/sentinel_robot"
    if (root / "application/config/sentinel_robot").exists() or (root / "application/config/wheel_leg_robot").exists():
        errors.append("旧配置目录必须迁移到 vehicle，拒绝两套数据来源")
    if branch == "main":
        if configured is not False:
            errors.append("main 必须保持 configured=false")
        if any(p.is_dir() or p.is_symlink() for p in product_path.parent.iterdir()):
            errors.append("main 不得保留活动目录或链接")
    if branch not in ("sentry-vision", "sentry-导航分支", "main") and sentinel.exists():
        errors.append("未启用的车型不得保留哨兵活动配置")
    if branch in ("sentry-vision", "sentry-导航分支") and configured is True:
        for name in SENTINEL_FILES:
            path = sentinel / name
            try:
                if path.resolve() != path or not path.is_file() or path.stat().st_size == 0:
                    errors.append(f"已配置 sentry 缺少有效配置文件：{name}")
            except OSError as exc:
                errors.append(f"无法读取哨兵配置 {name}：{exc}")

    car = root / "vehicle/mecanum_robot"
    if branch == "Mecanum-Infantry":
        if product.get("mcu") != "STM32F407IGH6" or product.get("shooter") != "feedback-only":
            errors.append("麦轮步兵必须使用单板 F407 和只读发射机构")
        for name in ("cmake/firmware.cmake", "cmake/f407ig.ld", "include/infantry.h",
                     "board/main.c", "board/usb.c", "src/wire.c", "src/vision.c", "src/control.c"):
            path = car / name
            if path.resolve() != path or not path.is_file() or not path.stat().st_size:
                errors.append(f"麦轮步兵缺少有效配置文件：{name}")
    elif car.exists() or car.is_symlink():
        errors.append("非麦轮步兵产品不得保留本车活动配置")

    if identity_only:
        return errors  # CMake 配置不依赖归档存在或 Git 历史；发布检查仍走完整路径。
    manifest_path = root / "firmware/latest/manifest.json"
    if not manifest_path.exists() and not manifest_path.is_symlink():
        return errors  # 中间开发提交可以没有固件，不能仅因未打包就否定源码。
    if configured is not True:
        errors.append("未配置产品不得有 firmware/latest/manifest.json")
    if not _inside(manifest_path, root):
        return errors + ["firmware/latest/manifest.json 不得指向仓库外"]
    try:
        manifest = _read_object(manifest_path)
    except (OSError, UnicodeError, ValueError) as exc:
        return errors + [f"无法读取固件清单：{exc}"]
    if not isinstance(manifest.get("preset"), str) or manifest["preset"] != preset:
        errors.append("固件清单 preset 与产品 firmware_preset 不一致")
    build_id = manifest.get("build_id")
    if not isinstance(build_id, str) or not re.fullmatch(r"(?:[0-9a-fA-F]{2})+", build_id):
        errors.append("build_id 必须是非空、偶数位十六进制字符串")
    source = manifest.get("source_commit")
    if not isinstance(source, str) or not re.fullmatch(r"[0-9a-fA-F]{40}|[0-9a-fA-F]{64}", source):
        errors.append("source_commit 必须是完整 Git 提交哈希")
    elif not skip_git:
        try:
            result = subprocess.run(
                ["git", "-C", str(root), "merge-base", "--is-ancestor", source, "HEAD"],
                capture_output=True, text=True, timeout=20, check=False,
            )  # 只读提交图；不会切换分支或修改索引。
            if result.returncode != 0:
                errors.append("source_commit 不是当前 HEAD 的已知祖先或 Git 检查失败")
        except (OSError, subprocess.TimeoutExpired) as exc:
            errors.append(f"无法检查 source_commit：{exc}")

    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, dict) or not artifacts:
        return errors + ["artifacts 必须是非空文件字典"]
    if branch == "Mecanum-Infantry":
        pair = {f"{p}.{ext}" for p in ("c-observe", "c-vision") for ext in ("elf", "bin", "hex")}
        if set(artifacts) != pair or manifest.get("shooter") != "feedback-only":
            errors.append("麦轮步兵归档必须有观察和视觉两套 ELF/BIN/HEX，并标明发射机构只读")
        if manifest.get("board") != board or manifest.get("mcu") != product.get("mcu"):
            errors.append("固件清单板型或 MCU 与本车不符")
    for name, metadata in artifacts.items():
        if not isinstance(name, str) or name in ("", ".", "..") or any(c in name for c in "/\\:\0"):
            errors.append(f"产物键必须是单个文件名，不能含路径：{name!r}")
            continue  # 拒绝目录跳转、Windows 盘符和反斜杠后再尝试访问文件。
        path = manifest_path.parent / name
        if not _inside(path, manifest_path.parent) or not _inside(path, root):
            errors.append(f"产物不得通过链接指向目录外：{name}")
            continue
        if not isinstance(metadata, dict):
            errors.append(f"产物 {name} 必须提供 sha256 和 size")
            continue
        size, digest = metadata.get("size"), metadata.get("sha256")
        if not isinstance(size, int) or isinstance(size, bool) or size < 0:
            errors.append(f"产物 {name} 的 size 必须是非负整数")
        if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-fA-F]{64}", digest):
            errors.append(f"产物 {name} 的 sha256 格式错误")
        try:
            if not path.is_file():
                errors.append(f"产物文件不存在：{name}")
                continue
            if path.stat().st_size != size:
                errors.append(f"产物大小不符：{name}")
            if _sha256(path) != str(digest).lower():
                errors.append(f"产物 SHA-256 不符：{name}")
        except OSError as exc:
            errors.append(f"无法读取产物 {name}：{exc}")
    return errors


def main() -> int:
    """命令行入口；输出检查结果，不创建或改写文件。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd(), help="待检查仓库根目录")
    parser.add_argument("--skip-git", action="store_true", help="仅测试样本跳过提交祖先关系检查")
    parser.add_argument("--branch", help="推送事件给出的实际目标分支")
    parser.add_argument("--identity-only", action="store_true", help="只检查产品声明和活动配置，不验历史归档")
    args = parser.parse_args()
    errors = check(args.root, skip_git=args.skip_git, identity_only=args.identity_only)
    if not errors and args.branch:
        declared = _read_object(args.root / "vehicle/product.json")["branch"]
        if canonical(declared) != args.branch:
            errors.append(f"产品声明 {declared} 与推送目标 {args.branch} 不符")
    for error in errors:
        print(f"ERROR: {error}")
    if errors:
        return 1
    print("PASS: 产品身份和活动配置" if args.identity_only else "PASS: 产品身份、活动配置及已有固件清单检查通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
