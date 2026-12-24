"""Infantry 单腿瞬时状态的独立 Python 基准。输入车体系绝对杆角、角速度，单位 rad、rad/s。"""
import argparse
import json
import math

if __package__:
    from . import leg_kinematics as kin
else:
    import leg_kinematics as kin


def from_angles(alpha_rad, beta_rad, alpha_rate_rad_s, beta_rate_rad_s):
    """按两段夹角和余弦定理求状态；无效、共线或溢出时抛出 ValueError。"""
    kin._check_numbers(alpha_rad, beta_rad, alpha_rate_rad_s, beta_rate_rad_s)
    a, b = kin.THIGH, kin.SHANK
    delta = beta_rad - alpha_rad
    if not math.isfinite(delta):
        raise ValueError("两段角差不是有限值")
    c, s = math.cos(delta), math.sin(delta)
    if abs(c) >= 1 - kin.COLLINEAR:
        raise ValueError("两杆接近共线，不发布整组状态")

    # 以大腿为临时零方向。和 C 的轮心速度投影分开推导，避免两边复制同一个错误。
    l2 = (a - b)**2 + 2*a*b*(1 + c)  # 展开后即 a² + b² + 2ab cos(β−α)。
    length = math.sqrt(l2)
    offset = math.atan2(b*s, a + b*c)  # 虚拟腿相对大腿的偏角。
    swing = math.remainder(alpha_rad + offset, math.tau)
    u, v = alpha_rate_rad_s, beta_rate_rad_s
    length_rate = ((a*b*s)*u - (a*b*s)*v) / length  # 对 L² 求导；两杆同速时相消。
    # 对大腿角和相对偏角一起求导。系数随弯曲程度变化，不是两个速度的算术平均。
    swing_rate = ((a*a + a*b*c)*u + (b*b + a*b*c)*v) / l2
    if not all(map(math.isfinite, (length, swing, length_rate, swing_rate))):
        raise ValueError("状态超出浮点数表示范围")
    return dict(length_m=length, swing_rad=swing, length_rate_m_s=length_rate,
                swing_rate_rad_s=swing_rate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true", help="合成算例：大腿向下，小腿向前")
    source.add_argument("--motion", type=float, nargs=4, metavar=("ALPHA", "BETA", "WA", "WB"),
                        help="两个绝对角和两个绝对角速度，大腿在前，小腿在后")
    args = parser.parse_args()
    values = (0.0, math.pi/2, 2.0, -1.0) if args.demo else args.motion
    try:
        state = from_angles(*values)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(dict(source="synthetic" if args.demo else "user_input_unverified",
                          motion=values, **state, motor_output_authorized=False), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
