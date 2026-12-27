"""核对 MC-02 两个实际交付目标的 ELF；不读设备，不把反汇编当作引脚实测。"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys


BOUNDARIES = {
    "__mc02_flash_start__": 0x08000000, "__mc02_flash_end__": 0x080C0000,
    "__mc02_param_a_start__": 0x080C0000, "__mc02_param_a_end__": 0x080E0000,
    "__mc02_param_b_start__": 0x080E0000, "__mc02_param_b_end__": 0x08100000,
    "_estack": 0x24020000,
}
BRANCH = re.compile(r"\s(blx?|b\.w|b\.n)\s+[0-9a-f]+\s+<([^>]+)>")


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def run(elf: Path, tool: str, *args: str) -> str:
    return subprocess.check_output(["arm-none-eabi-" + tool, *args, str(elf)], encoding="utf-8")


def check_sequence(text: str, calls: tuple[str, ...]) -> None:
    """检查保留的直接调用及相对顺序；不据此推断设备已完成启动。"""
    names = [x[1] for x in BRANCH.findall(text)]
    index = 0
    for name in calls:
        if name not in names[index:]:
            raise ValueError(f"启动调用丢失或顺序错误：{name}")
        index = names.index(name, index) + 1


def gpio_fingerprint(body: str) -> str:
    """直接跳转只比较符号；其余指令、立即数和 GPIO 地址常量逐字比较。"""
    instructions = []
    for line in body.splitlines():
        match = re.match(r"^\s*[a-f0-9]+:\s+([^;]+)", line)
        if not match:
            continue
        jump = BRANCH.search(line)
        instructions.append(" ".join(jump.groups()) if jump else " ".join(match[1].split()))
    require(bool(instructions), "找不到 GPIO 初始化指令")
    return hashlib.sha256("\n".join(instructions).encode()).hexdigest()


def examine(elf: Path) -> dict:
    symbols = {}
    for line in run(elf, "nm", "-S", "--defined-only").splitlines():
        fields = line.split()
        if len(fields) in (3, 4):
            symbols[fields[-1]] = (int(fields[0], 16), int(fields[1], 16) if len(fields) == 4 else 0)
    for key, expected in BOUNDARIES.items():
        require(symbols.get(key, (None,))[0] == expected, f"链接分区不符：{key}")
    flash_end = 0
    for line in run(elf, "readelf", "-Wl").splitlines():
        fields = line.split()
        if fields[:1] != ["LOAD"]:
            continue
        physical, length = int(fields[3], 16), int(fields[4], 16)
        if length:
            require(0x08000000 <= physical < physical + length <= 0x080C0000,
                    "装载段落入参数区或固件区之外")
            flash_end = max(flash_end, physical + length)
    require(flash_end > 0, "ELF 无有效装载段")
    for name in ("default_task_control", "xTaskCreateStatic", "htim23", "TIM23_IRQHandler", "HAL_InitTick"):
        require(symbols.get(name, (0, 0))[1] > 0, f"缺少静态任务或时基符号：{name}")
    require(symbols.get("default_task_stack", (0, 0))[1] == 1280 * 4, "默认任务静态栈不是 1280 字")
    for name in ("StartLCDTASK", "BMI088CalibRequest", "MX_I2C2_Init", "MX_OCTOSPI2_Init"):
        require(name not in symbols, f"发现不属于交付配置的入口：{name}")

    assembly = run(elf, "objdump", "-d")
    functions = re.split(r"(?m)^[\da-f]+ <([^>]+)>:\s*$", assembly)
    body = dict(zip(functions[1::2], functions[2::2]))
    check_sequence(body["main"], ("BSP_SafetyStartupLatchOutputsOff", "HAL_Init", "SystemClock_Config",
                                  "BSPStartupProtectionInit", "MX_GPIO_Init", "MX_DMA_Init",
                                  "RobotInit", "PlatformPeripheralStartupFinish", "BSP_WatchdogFeed",
                                  "MX_FREERTOS_Init", "osKernelStart"))
    check_sequence(body["MX_FREERTOS_Init"], ("osThreadCreate",))
    check_sequence(body["StartDefaultTask"], ("RobotStartupRun", "MX_USB_DEVICE_Init", "USBTransportProcess"))
    require(sum(callee == "MX_USB_DEVICE_Init" for _, callee in BRANCH.findall(assembly)) == 1,
            "USB 初始化的直接调用点不是一个")
    check_sequence(body["HAL_InitTick"], ("HAL_TIM_Base_Init", "HAL_TIM_Base_Start_IT"))
    check_sequence(body["HAL_TIM_PeriodElapsedCallback"], ("HAL_IncTick",))
    require("4000e000" in body["HAL_TIM_PeriodElapsedCallback"], "未找到 TIM23 地址常量")
    gpio = body["MX_GPIO_Init"]
    check_sequence(gpio, ("HAL_GPIO_WritePin", "HAL_GPIO_Init"))
    require("58020800" in gpio and "58020400" in gpio and "#57344" in gpio, "找不到 GPIOC、GPIOB 或三路电源掩码")
    return {"elf": elf.name, "sha256": hashlib.sha256(elf.read_bytes()).hexdigest(),
            "gpio": gpio_fingerprint(gpio), "stack_words": 1280, "usb_init_sites": 1,
            "timebase": "TIM23", "flash_image_end": hex(flash_end),
            "reserved": [hex(BOUNDARIES["__mc02_param_a_start__"]), hex(BOUNDARIES["__mc02_param_b_end__"])]}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    parser.add_argument("--reference", type=Path, help="同目标、同工具链的已审查交付 ELF")
    args = parser.parse_args()
    current = examine(args.elf)
    if args.reference:
        reference = examine(args.reference)
        require(current["gpio"] == reference["gpio"], "GPIO 初始化与交付物不同，请检查编译器和三路上电保护")
        current["reference_sha256"] = reference["sha256"]
    print(json.dumps(current, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f"启动产物检查失败：{error}")
