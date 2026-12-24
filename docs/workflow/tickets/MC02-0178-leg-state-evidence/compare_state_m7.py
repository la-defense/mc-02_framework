"""用上次已验证的 Cortex-M7 模拟器运行状态解算。只装载独立 ELF，不访问外设。"""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "MC02-0178-kinematics-evidence"))
from compare_m7 import ARG0, ARG1, OUT, RAM, M7, arm
from tools.wheel_leg import compare_leg_state as cross

WINDOW = RAM + 0x2300  # 与原来的输入区、输出区分开存放。


class StateM7(M7):
    def WheelLegStateFromAngles(self, q, rates, out):
        self.cpu.mem_write(ARG0, bytes(q))
        self.cpu.mem_write(ARG1, bytes(rates))
        return self.call("WheelLegStateFromAngles", out, ARG0, ARG1, OUT)

    def WheelLegStateFromFeedback(self, first, second, window, out):
        self.cpu.mem_write(ARG0, bytes(first))
        self.cpu.mem_write(ARG1, bytes(second))
        self.cpu.mem_write(WINDOW, bytes(window))
        # 原仿真入口负责 R0 至 R2，第四个指针按 ARM 调用约定通过 R3 传递。
        self.cpu.reg_write(arm.UC_ARM_REG_R3, OUT)
        return self.call("WheelLegStateFromFeedback", out, ARG0, ARG1, WINDOW)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    cpu = StateM7(parser.parse_args().elf)
    result = cross.compare(cpu)
    print(json.dumps(dict(target="Cortex-M7 instruction emulation", calls=cpu.calls, **result),
                     indent=2, allow_nan=False))
