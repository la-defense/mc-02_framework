#!/usr/bin/env python3
"""核实当前 Ninja 构建读到的车型数据。只读编译数据库和依赖，不运行固件。"""

from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ACTIVE = Path("vehicle/sentinel_robot")
FIXTURE = Path("tests/fixtures/sentinel_robot")


def active_objects(folder: Path) -> dict[str, Path]:
    """将命令中的实际输出映射回源文件，排除上次构建留下的过期对象。"""
    rows = json.loads((folder / "compile_commands.json").read_text(encoding="utf-8"))
    objects = {}
    for row in rows:
        command = row.get("arguments") or shlex.split(row["command"])
        source = (Path(row["directory"]) / row["file"]).resolve()
        output = (Path(row["directory"]) / command[command.index("-o") + 1]).resolve()
        objects[output.relative_to(folder).as_posix()] = source
    return objects


def origins(root: Path, objects: dict[str, Path], deps: str, *, configured: bool, host: bool) -> list[str]:
    """比较输入的真实路径，而不凭同名头文件或成功退出码判断。"""
    if not host and not configured:
        raise ValueError("未配置产品不能使用主机夹具生成固件")
    expected, forbidden = (ACTIVE, FIXTURE) if configured else (FIXTURE, ACTIVE)
    required = {"imu_mount.c", "gimbal_input.c", "sentinel_chassis_config.c", "sentinel_chassis_config.h"}
    if configured:
        required.update({"sentinel_config.c", "sentinel_config.h"})
    if host:
        required.add("vehicle_input_limits.h")
    actual = set()
    compiled = set(objects.values())
    current = None
    # Ninja 同时保留旧目录记录，所以只看本次命令实际输出且有效的条目。
    for line in deps.splitlines():
        if not line.startswith("    "):
            key, _, status = line.partition(": #deps ")
            current = objects.get(key) if status.endswith("(VALID)") else None
            continue
        if current is None:
            continue
        token = line.strip()
        if Path(token).name not in required:
            continue
        path = Path(token).resolve()
        if path.parent != root / expected:
            raise ValueError(f"{current} 读取了错误的车型数据：{path}，应来自 {expected}")
        actual.add(path.name)
    for path in compiled:
        if path.is_relative_to(root / forbidden) or path.is_relative_to(root / "application/config"):
            raise ValueError(f"编译清单混入了错误的配置来源：{path}")
        if path.name in required and path.parent != root / expected:
            raise ValueError(f"编译了同名配置副本：{path}")
    missing = required - actual
    missing.update(name for name in required if name.endswith(".c") and root / expected / name not in compiled)
    if missing:
        raise ValueError(f"当前构建缺少有效的车型输入：{sorted(missing)}")
    return [str(expected / name) for name in sorted(actual)]


def mecanum_origins(root: Path, objects: dict[str, Path], deps: str, *, host: bool) -> list[str]:
    """同一主机工程含历史哨兵用例，不能让它的夹具流入麦轮回放或固件。"""
    car = root / "vehicle/mecanum_robot"
    required = {car / p for p in ("src/wire.c", "src/vision.c", "src/control.c",
                                  "include/infantry.h", "board/tusb_config.h")}
    used = set()
    current = None
    for line in deps.splitlines():
        if not line.startswith("    "):
            key, _, status = line.partition(": #deps ")
            current = objects.get(key) if status.endswith("(VALID)") else None
            if host and not key.startswith("mecanum/"):
                current = None
            continue
        if current is None:
            continue
        path = Path(line.strip()).resolve()
        if (path.is_relative_to(root / ACTIVE) or path.is_relative_to(root / FIXTURE) or
                path.name in {"sentinel_config.h", "sentinel_chassis_config.h"}):
            raise ValueError(f"{current} 意外读取哨兵配置：{path}")
        if path in required:
            used.add(path)
    missing = (required - used) | {p for p in required if p.suffix == ".c" and p not in objects.values()}
    if missing:
        raise ValueError(f"缺少当前麦轮车构建的输入：{sorted(missing)}")
    return sorted(str(p.relative_to(root)) for p in used)


def verify(folder: Path, *, host: bool) -> None:
    """从工作树读取产品身份，再检查该构建目录的实际源码与头依赖。"""
    product = json.loads((ROOT / "vehicle/product.json").read_text(encoding="utf-8"))
    if type(product.get("configured")) is not bool:
        raise ValueError("configured 必须为布尔值")
    deps = subprocess.run(["ninja", "-C", str(folder), "-t", "deps"], check=True,
                          capture_output=True, text=True, timeout=90).stdout
    objects = active_objects(folder.resolve())
    if product["configured"] and product.get("product") == "mecanum":
        inputs = mecanum_origins(ROOT, objects, deps, host=host)
        if host:
            inputs += origins(ROOT, objects, deps, configured=False, host=True)
    else:
        inputs = origins(ROOT, objects, deps, configured=product["configured"], host=host)
    print("PASS: 本次构建使用 " + "、".join(inputs))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, required=True)
    parser.add_argument("--host", action="store_true", help="主机回归；非哨兵产品的哨兵测试读取历史样本")
    args = parser.parse_args()
    try:
        verify(args.build_dir, host=args.host)
    except (OSError, KeyError, IndexError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f"配置来源检查失败：{exc}")
