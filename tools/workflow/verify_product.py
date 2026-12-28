#!/usr/bin/env python3
"""由产品声明构建并核对实际交付目标，使用 WSL 工具链，不写入历史归档。"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import check_product_layout
import check_config_inputs
from branch_policy import TARGETS, Target, canonical

ROOT = Path(__file__).resolve().parents[2]


def check_sources(root: Path, folder: Path, target: Target) -> None:
    """检查实际输入，防止只改了预设名，仍在编译另一套业务或测试配置。"""
    commands = json.loads((folder / "compile_commands.json").read_text(encoding="utf-8"))
    sources = {(Path(row["directory"]) / row["file"]).resolve() for row in commands}
    active = (root / "vehicle/sentinel_robot/sentinel_config.c").resolve()
    expected = (root / target.command).resolve()
    entries = {(root / t.command).resolve() for t in TARGETS.values()}
    if sources & entries != {expected} or active not in sources:
        raise ValueError(f"实际预设必须选择 {expected} 和 {active}")
    if any((root / "tests").resolve() in path.parents for path in sources):
        raise ValueError("交付目标混入了测试文件")


def main() -> int:
    """构建且只检查声明的预设；没有真实产品时拒绝，不借用台架配置。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parallel", type=int, default=2)
    args = parser.parse_args()
    errors = check_product_layout.check(ROOT)
    if errors:
        raise ValueError("; ".join(errors))
    product = json.loads((ROOT / "vehicle/product.json").read_text(encoding="utf-8"))
    target = TARGETS.get(canonical(product["branch"]))
    if not product["configured"] or not target or target.preset != product["firmware_preset"]:
        raise ValueError("未配置或没有匹配的产品目标，禁止生成固件")
    if product["product"] == "mecanum":
        # 两份固件一起检查，确保只读镜像没有链接控制帧出口。
        script = ROOT / "vehicle/mecanum_robot/tests/verify_vehicle.py"
        subprocess.run([sys.executable, str(script), "--parallel", str(args.parallel)], cwd=ROOT, check=True)
        return 0
    folder = ROOT / "build/wsl" / target.preset
    elf = folder / f"Basic_Framework_MC02_commissioning_{target.target}.elf"
    subprocess.run(["cmake", "--preset", target.preset], cwd=ROOT, check=True)
    check_sources(ROOT, folder, target)
    subprocess.run(["cmake", "--build", str(folder), "--parallel", str(args.parallel)],
                   cwd=ROOT, check=True)
    subprocess.run([sys.executable, str(Path(__file__).with_name("check_firmware_profile.py")),
                    str(elf), "--build-dir", str(folder), "--profile", "commissioning",
                    "--commissioning-target", target.target, "--role", "single",
                    "--vision-transport", "usb", "--ui-disabled"], cwd=ROOT, check=True)
    check_config_inputs.verify(folder, host=False)
    # 仅比较同一产品的上电路径，不让整份新 ELF 与旧归档互相替代。
    reference = ROOT / "firmware/latest" / elf.name
    subprocess.run([sys.executable, str(Path(__file__).with_name("check_startup_elf.py")),
                    str(elf), "--reference", str(reference)], cwd=ROOT, check=True)
    print(f"PASS: {target.preset} -> {target.command} -> {elf.name}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f"产品验证失败：{error}")
