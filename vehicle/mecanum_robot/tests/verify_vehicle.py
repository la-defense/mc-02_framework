#!/usr/bin/env python3
"""核对当前产品的真实构建输入和交付文件。只在 build 目录生成本地包，不烧录、不改历史归档。

从仓库根运行 python3 tools/workflow/verify.py --firmware，或单独运行本脚本。
--archive 只打包已构建并通过检查的镜像；更换源码后应先重新构建。
"""
import argparse
import json
from pathlib import Path
import subprocess
import zipfile

from check_image import check, require

ROOT = Path(__file__).resolve().parents[3]
PRESETS = ("c-observe", "c-vision")
CAR = "vehicle/mecanum_robot"
ST = "third_party/mecanum/STM32F4xx"
USB = "third_party/mecanum/tinyusb/src"


def check_sources(folder: Path, name: str) -> None:
    """检查本次编译清单和实际头文件，不能凭目录里恰好有一份同名 ELF 判定通过。"""
    rows = json.loads((folder / "compile_commands.json").read_text(encoding="utf-8"))
    required = {
        f"{CAR}/board/main.c", f"{CAR}/board/usb.c", f"{CAR}/board/usb_descriptors.c",
        f"{CAR}/src/vision.c", f"{CAR}/src/wire.c", f"{CAR}/src/supervisor.c", f"{CAR}/src/control.c",
        "framework/modules/kinematics/mecanum.c", "framework/modules/communication/vision/vision_protocol.c",
        "application/vision/vision_control.c", "application/cmd/vehicle/integrated_rc_mode.c",
        f"{ST}/Source/Templates/gcc/startup_stm32f407xx.s", f"{USB}/class/cdc/cdc_device.c",
        f"{USB}/portable/synopsys/dwc2/dcd_dwc2.c"
    }
    actual = set()
    for row in rows:
        path = (Path(row["directory"]) / row["file"]).resolve().relative_to(ROOT).as_posix()
        require(path.startswith((f"{CAR}/board/", f"{CAR}/src/", "framework/modules/",
                                 "framework/common/", f"{ST}/", f"{USB}/")) or path in required,
                f"出现未声明的源码：{path}")
        command = row["command"]
        for flag in ("-DSTM32F407xx", "-DHSE_VALUE=12000000U", "-mcpu=cortex-m4", "-mfloat-abi=hard",
                     "-mfpu=fpv4-sp-d16", f"-DENABLE_JOINT={int(name == 'c-vision')}"):
            require(flag in command.split(), f"{path} 缺少 {flag}")
        actual.add(path)
    require(required <= actual, f"缺少本车源码 {sorted(required - actual)}")
    require((f"{CAR}/board/transmit.c" in actual) == (name == "c-vision"), "CAN 发送隔离失败")
    # 使用 Ninja 的真实依赖记录，检查头文件有没有被旧的哨兵配置或 H7 设备头替换。
    deps = subprocess.check_output(["ninja", "-C", str(folder), "-t", "deps"], text=True)
    headers = {Path(line.strip()).resolve() for line in deps.splitlines() if line.startswith("    ")}
    for header in (f"{ST}/Include/stm32f407xx.h", f"{CAR}/board/tusb_config.h",
                   f"{CAR}/include/infantry.h", "framework/modules/communication/vision/vision_protocol.h"):
        require(ROOT / header in headers, f"未实际包含 {header}")
    for path in headers:
        parts = path.relative_to(ROOT).parts if path.is_relative_to(ROOT) else ()
        require("sentinel_robot" not in parts and "tests" not in parts and
                not path.name.lower().startswith("stm32h7"), f"错误依赖：{path}")


def verify(name: str, args: argparse.Namespace) -> None:
    """先确定当前预设，再检查镜像和归档。ZIP 内记录的是本次重建值，非板上身份。"""
    folder = args.build_root.resolve() / name
    if not args.archive:
        subprocess.run(["cmake", "--preset", name, "-B", str(folder)], cwd=ROOT, check=True)
        subprocess.run(["cmake", "--build", str(folder), "--parallel", str(args.parallel)], cwd=ROOT, check=True)
    check_sources(folder, name)
    report = check(folder / (name + ".elf"))
    if args.archive:
        target = ROOT / "build/firmware-archives" / (name + ".zip")
        target.parent.mkdir(exist_ok=True, parents=True)
        with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as package:
            for filename in report["files"]:
                package.write(folder / filename, filename)
            package.writestr("image.json", json.dumps(report, indent=2) + "\n")
        with zipfile.ZipFile(target) as package:
            require(package.testzip() is None, f"无法读取 {target}")
        print(target)
    print(f"PASS: {name} F407 CDC/SP, Build ID={report['build_id']}, CAN TX={report['can_tx_linked']}")


def check_published() -> None:
    """清单散列之外，直接从已发布 ELF 读回两个身份。允许当前源码领先于上次归档。"""
    latest = ROOT / "firmware/latest"
    manifest = latest / "manifest.json"
    if not manifest.is_file():
        return
    record = json.loads(manifest.read_text(encoding="utf-8"))
    for name in PRESETS:
        published = check(latest / (name + ".elf"))
        require(record["images"][name]["build_id"] == published["build_id"], f"{name} 发布身份不符")
        if name == "c-vision":
            require(record["build_id"] == published["build_id"], "交付预设 Build ID 不匹配")
        for filename, data in published["files"].items():
            expected = {"size": data["bytes"], "sha256": data["sha256"]}
            require(record["artifacts"][filename] == expected, f"发布文件与清单不符：{filename}")
    print("PASS: 已归档两套镜像及 Build ID")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parallel", type=int, default=3)
    parser.add_argument("--build-root", type=Path, default=ROOT / "build/wsl")
    parser.add_argument("--presets", nargs="+", choices=PRESETS, default=PRESETS)
    parser.add_argument("--archive", action="store_true")
    args = parser.parse_args()
    if args.parallel < 1:
        parser.error("--parallel 必须为正数")
    check_published()
    for name in args.presets:
        verify(name, args)


if __name__ == "__main__":
    main()
