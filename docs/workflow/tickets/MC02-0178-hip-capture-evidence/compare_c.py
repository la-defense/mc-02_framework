"""用本机编译的 dm_protocol.c 核对离线 Python 换算；只传内存数组，不访问 CAN。"""
import argparse
import ctypes as c
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import hip_feedback as rx


class Range(c.Structure):
    """与 dm_protocol.h 的 DMProtocolRange_t 保持字段顺序一致。"""
    _fields_ = [(name, c.c_float) for name in ("position_max", "velocity_max", "torque_max")]


class Feedback(c.Structure):
    """前三个量是浮点量，其余四项按单字节原值核对。"""
    _fields_ = [(name, c.c_float) for name in ("position", "velocity", "torque")] + [
        (name, c.c_uint8) for name in ("state", "motor_id", "mos_temperature", "rotor_temperature")]


def compare(library):
    """枚举位置全码域，速度及扭矩各覆盖 4096 个码，并非三者的笛卡尔积。"""
    decoder = c.CDLL(str(library.resolve())).DMProtocolDecodeFeedback
    decoder.argtypes = [c.POINTER(Range), c.POINTER(c.c_uint8), c.c_uint8, c.POINTER(Feedback)]
    decoder.restype = c.c_uint8
    table = rx.profiles()
    limits = Range(*table[1][2])
    result = Feedback()
    peaks = [0.0, 0.0, 0.0]
    for p in range(65536):
        motor = 1 + p % 4
        v = p & 4095
        t = (p * 73 + 17) & 4095  # 73 与 4096 互素，扭矩与速度用不同序列，防止拆错半字节。
        flags = (p // 4) % 16
        if p in (0x33, 0x55, 0xAA):
            flags = 1  # 不触发失能状态下的参数回包歧义；这里只比数值，绝不据此接受该帧。
        payload = bytes([(flags << 4) | motor]) + p.to_bytes(2, "big")
        payload += ((v << 12) | t).to_bytes(3, "big") + bytes((25, 29))
        data = (c.c_uint8 * 8).from_buffer_copy(payload)
        if not decoder(c.byref(limits), data, 8, c.byref(result)):
            raise ValueError(f"C 解码失败：{p}")
        reason, fields = rx.decode(rx.Frame(p, motor, "std_rx", 8, payload), table)
        expected = "candidate" if flags == 0 else "enabled" if flags == 1 else "fault_or_unknown"
        if reason != expected or fields["p_code"] != p:
            raise ValueError(f"Python 判定或位置原码不符：{p}")
        reported = (result.state, result.motor_id, result.mos_temperature, result.rotor_temperature)
        if reported != (flags, motor, 25, 29) or reported != tuple(
                fields[f] for f in ("state", "motor_id", "mos_raw", "coil_raw")):
            raise ValueError(f"状态、编号或温度不符：{p}")
        c_values = (result.position, result.velocity, result.torque)
        for i, key in enumerate(("p_rad", "v_rad_s", "t_nm")):
            err = abs(c_values[i] - fields[key])
            if not math.isfinite(err) or err > 1e-5:
                raise ValueError(f"浮点换算超差：{p} {key} {err}")
            peaks[i] = max(peaks[i], err)
    return dict(kind="synthetic_decoder_crosscheck", p_codes=65536, v_codes=4096, t_codes=4096,
                max_abs_difference=dict(zip(("rad", "rad_s", "N_m"), peaks)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("library", type=Path)
    print(json.dumps(compare(parser.parse_args().library), indent=2))
