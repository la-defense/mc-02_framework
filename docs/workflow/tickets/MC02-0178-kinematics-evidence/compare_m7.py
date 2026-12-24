"""用 Cortex-M7 指令仿真执行离线几何库中的三个函数，不模拟整板或外设。

输入为本票据按固定地址链接的独立 ELF；该文件不含启动代码，不可用于烧录。
"""
import argparse
import ctypes as ct
import json
from pathlib import Path
import struct
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_PROT_READ, UC_PROT_EXEC, UC_PROT_WRITE
from unicorn import arm_const as arm

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import compare_kinematics as cross

FLASH = 0x08000000
RAM = 0x20000000
END = FLASH + 0xF000  # LR 指向仿真终点，不执行该地址的指令。
STACK = RAM + 0x10000
ARG0, ARG1, OUT = RAM + 0x2000, RAM + 0x2100, RAM + 0x2200


class M7:
    """用 RAM 传结构体，按 hard-float 约定从 D0、D1 传入逆解的两个 double。"""

    def __init__(self, path):
        self.cpu = cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        # 本机 Unicorn 2.1.4 若额外传 UC_MODE_MCLASS，实际回读的是 M33。必须核对最终模型。
        cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M7)
        if cpu.ctl_get_cpu_model() != arm.UC_CPU_ARM_CORTEX_M7:
            raise RuntimeError("未选中 Cortex-M7")
        cpu.mem_map(FLASH, 0x10000, UC_PROT_READ | UC_PROT_EXEC)
        cpu.mem_map(RAM, 0x10000, UC_PROT_READ | UC_PROT_WRITE)
        with path.open("rb") as fp:
            elf = ELFFile(fp)
            if elf["e_machine"] != "EM_ARM" or not elf.little_endian or elf.elfclass != 32:
                raise ValueError("需要已链接的 32 位小端 Arm ELF")
            for seg in elf.iter_segments():
                if seg["p_type"] == "PT_LOAD":
                    start, size = seg["p_vaddr"], seg["p_memsz"]
                    # 不允许程序段覆盖参数、栈或返回点，也不映射任何外设。
                    if not (FLASH <= start <= start + size <= END or RAM <= start <= start + size <= ARG0):
                        raise ValueError("ELF 地址不符合本次独立链接布局")
                    cpu.mem_write(start, seg.data())
            self.symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()
                            if s.name.startswith("WheelLeg")}
        for name in ("WheelLegAnglesFromPositions", "WheelLegForward", "WheelLegInverse"):
            if not FLASH <= self.symbols[name] < END:
                raise ValueError(f"找不到有效入口：{name}")
        cpu.reg_write(arm.UC_ARM_REG_C1_C0_2, 0x00F00000)  # 允许使用浮点协处理器。
        cpu.reg_write(arm.UC_ARM_REG_FPEXC, 0x40000000)
        self.calls = 0

    def call(self, name, output, *arguments):
        cpu = self.cpu
        cpu.mem_write(OUT, bytes(output))  # 先写入调用前的值，以便检查错误分支是否清零。
        cpu.reg_write(arm.UC_ARM_REG_SP, STACK)
        cpu.reg_write(arm.UC_ARM_REG_LR, END | 1)
        for reg, value in zip((arm.UC_ARM_REG_R0, arm.UC_ARM_REG_R1, arm.UC_ARM_REG_R2), arguments):
            cpu.reg_write(reg, value & 0xFFFFFFFF)
        cpu.emu_start(self.symbols[name] | 1, END, count=50000)
        if cpu.reg_read(arm.UC_ARM_REG_PC) != END or cpu.reg_read(arm.UC_ARM_REG_SP) != STACK:
            raise ValueError(f"{name} 未正常返回")
        ct.memmove(ct.addressof(output), bytes(cpu.mem_read(OUT, ct.sizeof(output))), ct.sizeof(output))
        self.calls += 1
        return cpu.reg_read(arm.UC_ARM_REG_R0)

    def WheelLegAnglesFromPositions(self, a, b, out):
        self.cpu.mem_write(ARG0, bytes(a))
        self.cpu.mem_write(ARG1, bytes(b))
        return self.call("WheelLegAnglesFromPositions", out, ARG0, ARG1, OUT)

    def WheelLegForward(self, q, pose):
        self.cpu.mem_write(ARG0, bytes(q))
        return self.call("WheelLegForward", pose, ARG0, OUT)

    def WheelLegInverse(self, x, z, branch, q):
        for r, value in ((arm.UC_ARM_REG_D0, x), (arm.UC_ARM_REG_D1, z)):
            bits, = struct.unpack("<Q", struct.pack("<d", value))
            self.cpu.reg_write(r, bits)
        return self.call("WheelLegInverse", q, branch, OUT)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    machine = M7(parser.parse_args().elf)
    results = cross.compare(machine)
    print(json.dumps(dict(target="Cortex-M7 instruction emulation", calls=machine.calls, **results),
                     indent=2, allow_nan=False))
