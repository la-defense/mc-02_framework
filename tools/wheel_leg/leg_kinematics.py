"""Infantry 离线杆角与轮心换算。只读估计表；不访问串口、CAN 或驱动配置。

单侧必须提供同一姿态的两路 Position，单位 rad。两杆均以车体正下为零，朝前为正。
轮心相对髋轴，x 向车头、z 向上，单位 m。输出仅用于核对几何，不检查实车行程。
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

ZERO_FILE = (Path(__file__).resolve().parents[2] / "docs/workflow/tickets"
             / "MC02-0178-hip-capture-evidence/four-hip-zero-estimates.json")
THIGH = 0.210  # CAD 髋轴 H 到膝轴 K，单位 m。
SHANK = 0.250  # CAD 膝轴 K 到轮轴 W，单位 m。
LABELS = {"LB": 4, "LF": 1, "RB": 3, "RF": 2}
COLLINEAR = 1e-12  # 余弦离 ±1 太近时，数值上不区分两支。这不是实车限位。


def _check_numbers(*values):
    """只接受有限实数。布尔值在 Python 中也能作整数，需要单独排除。"""
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError("角度、位置和长度必须是有限实数")


def angle(channel, position_rad):
    """由同一上电基准的 Position 估算单杆角。保留原始角差，不猜测断电或跳圈。"""
    zero, sign = channel["p0_rad"], channel["sign"]
    _check_numbers(position_rad, zero, sign)
    if sign not in (-1, 1) or max(abs(position_rad), abs(zero)) > 12.5:
        raise ValueError("核对方向和达妙位置显示量程 ±12.5 rad")
    return sign * (position_rad - zero)  # 先减正下读数，再对左侧反号。


def forward(alpha, beta):
    """按大腿、小腿两个车体系绝对角求轮心。共线时可看位置，但不能唯一反求弯曲方向。"""
    _check_numbers(alpha, beta)
    x = THIGH * math.sin(alpha) + SHANK * math.sin(beta)  # 两段的前向投影相加。
    z = -THIGH * math.cos(alpha) - SHANK * math.cos(beta)  # 正下对应负 z。
    length = math.hypot(x, z)  # 虚拟腿长是髋到轮心的距离，不含轮胎半径。
    swing = math.atan2(x, -z)  # 从正下量角，向前为正。
    singular = abs(math.cos(beta - alpha)) >= 1 - COLLINEAR
    return dict(x_m=x, z_m=z, length_m=length, swing_rad=swing, singular=singular)


def inverse(x_m, z_m, branch):
    """按轮心位置求两个杆角（rad）。branch 是 sin(β−α) 的符号，必须由已知姿态指定。"""
    _check_numbers(x_m, z_m, branch)
    if branch not in (-1, 1):
        raise ValueError("弯曲分支应为 +1 或 -1")
    length = math.hypot(x_m, z_m)
    if not abs(THIGH - SHANK) < length < THIGH + SHANK:
        raise ValueError("轮心在几何范围外或两杆共线")
    # L² = a² + b² + 2ab cos(β−α)。只用余弦不能选出膝轴在哪一侧。
    cosine = (length*length - THIGH*THIGH - SHANK*SHANK) / (2*THIGH*SHANK)
    if abs(cosine) >= 1 - COLLINEAR:
        raise ValueError("两杆接近共线，不能区分弯曲方向")
    delta = branch * math.acos(cosine)  # 必须用传入的分支，不能一律取正。
    swing = math.atan2(x_m, -z_m)
    offset = math.atan2(SHANK * math.sin(delta), THIGH + SHANK * cosine)  # 轮心方向相对大腿的角。
    alpha = swing - offset  # 从整腿摆角扣去偏转，得到大腿方向。
    beta = alpha + delta  # 输出小腿绝对角，不把相对角当作小腿方向。
    return math.remainder(alpha, math.tau), math.remainder(beta, math.tau)


def jacobian(alpha, beta):
    """轮心位置对绝对杆角的导数，行依次为 x、z，列依次为大腿、小腿，单位 m/rad。"""
    _check_numbers(alpha, beta)
    # 各段只对自身绝对角求导。用电机读数作自变量时，还需乘各路方向符号。
    return ((THIGH * math.cos(alpha), SHANK * math.cos(beta)),
            (THIGH * math.sin(alpha), SHANK * math.sin(beta)))


def estimate(positions):
    """输入同一侧、同一姿态的两个带标签读数。无时间戳，程序不能替用户证明同步。"""
    if set(positions) == {"LB", "LF"}:
        thigh, shank = "LB", "LF"
    elif set(positions) == {"RB", "RF"}:
        thigh, shank = "RB", "RF"
    else:
        raise ValueError("一次只输入同一姿态的 LB、LF 或 RB、RF")
    table = json.loads(ZERO_FILE.read_text(encoding="utf-8"))
    if (table["status"] != "offline_estimates_only" or table["motor_output_authorized"] is not False
            or table["qualified_for_calibration"] is not False):
        raise ValueError("此工具只读取离线估计表")
    channels = table["channels"]
    if any(channels[label]["id"] != LABELS[label] for label in (thigh, shank)):
        raise ValueError("杆段标签与电机编号不符")
    alpha = angle(channels[thigh], positions[thigh])  # 后侧通道读大腿。
    beta = angle(channels[shank], positions[shank])  # 前侧通道读小腿。
    return dict(side=thigh[0], alpha_rad=alpha, beta_rad=beta, **forward(alpha, beta),
                status=table["status"], motor_output_authorized=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="用合成右腿读数演示，非实车姿态")
    for tag, motor in LABELS.items():
        parser.add_argument("--" + tag.lower(), type=float, dest=tag, help=f"ID {motor} 的 Position (rad)")
    args = parser.parse_args()
    positions = {tag: vars(args)[tag] for tag in LABELS if vars(args)[tag] is not None}
    if args.demo:
        if positions:
            parser.error("演示数据和输入读数不能混用")
        positions = {"RB": 1.8926915 + math.pi/6, "RF": 2.5082020 - math.pi/6}
    try:
        result = estimate(positions)
    except (ValueError, KeyError, OSError) as error:
        parser.error(str(error))
    print(json.dumps(dict(source="synthetic" if args.demo else "user_input_unverified",
                          positions_rad=positions, **result), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
