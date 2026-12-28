"""逐份核对 C 板 ELF、HEX 和 BIN。使用已有 Arm GCC 工具，无需连接调试器。

python tests/check_image.py build/c-observe/c-observe.elf build/c-vision/c-vision.elf
路径可在其他目录；三个文件的基名必须与预设相同。成功时向标准输出写 JSON。
"""
from pathlib import Path
import hashlib
import json
import os
import re
import struct
import subprocess
import sys
import tempfile

# F407 的异常号。外设中断号要加 16 个内核向量。
VECTORS = {
    16+67: "OTG_FS_IRQHandler",
    1: "Reset_Handler", 15: "SysTick_Handler",
    16+10: "EXTI4_IRQHandler", 16+20: "CAN1_RX0_IRQHandler",
    16+23: "EXTI9_5_IRQHandler", 16+37: "USART1_IRQHandler",
    16+39: "USART3_IRQHandler", 16+64: "CAN2_RX0_IRQHandler",
}
REQUIRED = {"InfantryInit", "InfantryCan", "InfantryDbus", "InfantryImu",
            "InfantryStep", "BoardInit", "StartReceivers", "StartWatchdog",
            "MecanumPrepareProjector", "MecanumPrepareEstimator",
            "ChassisKinematicsCalculatePrepared", "ChassisKinematicsEstimatePrepared",
            "InfantryVisionLink", "InfantryVisionInput", "InfantryVisionStatus",
            "UsbInit", "UsbPoll", "dcd_init", "cdcd_open", "tud_task_ext", "tusb_rhport_init",
            "tud_cdc_n_read", "tud_cdc_n_write", "VisionProtocolStreamFeed",
            "IntegratedRcModeStep", "VisionControlBuildGimbalCommand", "StdCmdAdaptManual", "PIDCalculate", "vehicle", "SystemInit"}


def invoke(program, *args):
    """始终读取工具的原始返回码；命令失败时不继续出具报告。"""
    return subprocess.check_output(["arm-none-eabi-" + program, *args],
                                   env=dict(os.environ, LC_ALL="C")).decode("utf8", "replace")


def require(ok, reason):
    """Python -O 模式下也不能略过出厂检查。"""
    if not ok:
        raise ValueError(reason)


def check(path):
    """通过相同目录中的 ELF 符号、段、向量表和反向导出检查一组产物。"""
    stem = path.stem
    require(stem in {"c-observe", "c-vision"} and path.suffix == ".elf", "文件名与预设不符")
    obj = invoke("readelf", "-h", "-A", "-n", path)
    require("v7E-M" in obj and "VFPv4-D16" in obj and "VFP registers" in obj,
            "预期 ARMv7E-M，FPv4-SP，硬浮点 ABI")
    build_id = re.search(r"Build ID: ([0-9a-f]{40})", obj)
    require(build_id, "缺少 ELF Build ID")
    symbols = {}
    for row in invoke("nm", "--defined-only", path).splitlines():
        words = row.split()
        if len(words) >= 3:
            symbols[words[2]] = int(words[0], 16)
    require(REQUIRED <= symbols.keys(), f"缺少生产入口 {sorted(REQUIRED-symbols.keys())}")
    for symbol in ("Transmit", "InfantryFrames"):
        require((symbol in symbols) == (stem == "c-vision"), f"{stem}: {symbol} 隔离错误")
    require(not {"VisionControlBuildShootCommand", "VisionControlSelectShootCommand",
                 "VisionControlBuildRemoteShootCommand", "VisionControlBuildMouseKeyShootCommand",
                 "ShootTask", "LoaderTask", "FrictionTask", "MX_FDCAN1_Init", "RobotCMDTask"}
            .intersection(symbols), "误链发射或 H723 任务")
    blob = path.with_suffix(".bin").read_bytes()
    require(392 <= len(blob) <= 1024 * 1024, "超出 STM32F407IG Flash")
    require(symbols["g_pfnVectors"] == 0x08000000, "向量表起点")
    vectors = struct.unpack_from("<98I", blob)
    require(vectors[0] == 0x20020000, "主栈不在 128 KiB SRAM 顶部")
    require(0x20000000 <= symbols["_sdata"] <= symbols["_ebss"] <= vectors[0]-16384, "SRAM 余量不足")
    for index, name in VECTORS.items():
        require(vectors[index] == (symbols[name] | 1) and symbols[name] != symbols["Default_Handler"],
                f"{name} 未连接到正确向量")
    require(int(re.search(r"Entry point address:\s+(\S+)", obj)[1], 16) == vectors[1], "复位地址")
    with tempfile.TemporaryDirectory() as d:
        target = Path(d) / "flash.bin"
        for ext, fmt in ((".elf", "elf32-littlearm"), (".hex", "ihex")):
            source = path.with_suffix(ext)
            invoke("objcopy", "-I", fmt, "--gap-fill", "0xff", "-O", "binary", source, target)
            require(target.read_bytes() == blob, f"{ext} 与 .bin 字节不一致")
        sections = invoke("objdump", "-b", "ihex", "-h", path.with_suffix(".hex"))
        require(re.search(r"\b08000000\b", sections), "HEX 缺少 0x08000000 起始记录")
    files = {}
    for ext in (".bin", ".hex", ".elf"):
        f = path.with_suffix(ext)
        data = f.read_bytes()
        files[f.name] = {"bytes":len(data), "sha256":hashlib.sha256(data).hexdigest()}
    return {"preset":stem, "build_id":build_id[1], "flash_base":"0x08000000",
            "msp":hex(vectors[0]), "reset_vector":hex(vectors[1]),
            "ram_to_bss_bytes":symbols["_ebss"]-0x20000000,
            "usb_fs_irq":hex(vectors[83]), "can_tx_linked": "Transmit" in symbols, "files":files}


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("请给出待验证的 c-observe.elf 或 c-vision.elf")
    print(json.dumps([check(Path(f)) for f in sys.argv[1:]], indent=2))
