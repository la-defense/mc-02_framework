"""离线比较手机量角与 DM 工具的 Position。只看数值是否一致，不生成控制参数。

仅用于杆段指向车体下半面、两端轴心可辨、且电机位置基准连续的记录。
输入顺序为 A、B、可选的独立 C。例：70.1,70,69.9:2.91 表示在同一固定姿态下
重新放尺读了三次，从车架前向往下约 70°，Position 为 2.91 rad。
若指向后下方，从车尾方向向下量，在整组角度前加“后”，例如 后30:2.1。
"""
from __future__ import annotations

import argparse
import json
import math
import statistics

if __package__:
    from . import hip_calibration as cal
else:
    import hip_calibration as cal


def read_pose(pair, pmax):
    """格式：下倾角度数:位置弧度。允许一或三次独立放尺；不能把不同姿态的角度混在一起。"""
    angles, p = pair.split(":")
    rear = angles.startswith("后")  # 角度尺通常只显示锐角，靠杆段朝前或朝后来区分方向。
    if rear:
        angles = angles[1:]
    values = [float(v) for v in angles.split(",")]
    if len(values) not in (1, 3) or not all(0 <= v <= 90 for v in values):
        raise ValueError("下倾角只能填 0 到 90 度。后下方加“后”，一处姿态填一次或三次。")
    p = float(p)
    if not -pmax <= p <= pmax:
        raise ValueError("Position 必须是配置量程内的弧度值。")
    theta = statistics.median(values)  # 重新放尺时偶然偏斜一次，对中位数的影响比均值小。
    q = theta - 90 if rear else 90 - theta  # 正下为 0°；前平为 +90°，后平为 −90°。
    return dict(inclinations_deg=values, spread_deg=max(values) - min(values),
                baseline="后" if rear else "前", q_deg=q, p_rad=p)


def assess(label, pairs, *, nominal=False):
    """A、B 只估计 1∶1 方向和参考；C 不参与计算参考。返回的差值不能证明实车零位有效。"""
    if label not in cal.SEGMENTS or len(pairs) not in (2, 3):
        raise ValueError("请选择一根杆，提供两个基准姿态，可另给一个独立核对角。")
    motors = {name: (motor_id, limits[0]) for name, motor_id, limits in cal.feedback.profiles().values()}
    motor_id, pmax = motors[label]
    poses = [read_pose(pair, pmax) for pair in pairs]
    positions = [row["p_rad"] for row in poses]
    angles = [row["q_deg"] for row in poses]
    # 任意两处接近半圈都要另选不相对的角度。不能仅凭前平、后平猜测轮轴走的是哪一边。
    if max(positions) - min(positions) >= math.pi - cal.MAX_ERROR or (
            math.radians(max(angles) - min(angles)) >= math.pi - cal.MAX_ERROR):
        raise ValueError("反馈或杆角跨度接近或超过半圈。另查重启和回绕，不能擅自加减整圈。")
    points = [(row["p_rad"], math.radians(row["q_deg"])) for row in poses]
    (pa, qa), (pb, qb) = points[:2]
    dp, dq = pb - pa, qb - qa  # 同一连续分支，两个角均以 rad 计算。
    if min(abs(dp), abs(dq)) < cal.MIN_TRAVEL:
        raise ValueError("两个基准角过近，不能可靠判断增减方向。")
    sign = 1 if dp * dq > 0 else -1
    span = abs(dp) - abs(dq)  # 正数表示 Position 变化更大，不能用拟合斜率把这项差异消掉。
    za, zb = pa - sign * qa, pb - sign * qb  # 各自反推正下时的 Position，保留这次上电的圈数。
    z = (za + zb) / 2  # 假设两次同等可信；不是写入驱动器的零点。

    issues = []
    if nominal:
        issues.append("nominal_only")  # 用名义姿态复算截图，不能当作手机实测角度。
    if any(math.radians(row["spread_deg"]) > cal.MAX_ERROR for row in poses):
        issues.append("angle_spread")  # 同一姿态重放尺的极差过大，不能只保留中位数。
    if abs(abs(dq / dp) - 1) > cal.MAX_GAIN_ERROR:
        issues.append("unexpected_gain")
    if abs(span) > cal.MAX_ERROR:
        issues.append("ab_mismatch")  # 先核对两点之差，避免平分后误报通过。

    error = None
    if len(poses) == 2:
        issues.append("no_holdout")
    elif not issues:
        # 第三个位置必须区别于前两个。共用三姿态程序的独立性与残差检查，不放宽其阈值。
        pc, qc = points[2]
        try:
            cal.fit(points)
        except ValueError as exc:
            issues.append(str(exc))
        if not issues or issues == ["holdout_error"]:
            error = math.degrees(sign * (pc - z) - qc)  # 只报告第三点误差，不反过来移动参考。

    return dict(label=label, configured_id=motor_id, poses=poses, observed_sign=sign,
                span_error_deg=math.degrees(span), reference_from_ab_rad=[za, zb],
                diagnostic_zero_rad=z, holdout_error_deg=error, issues=issues,
                approved_offset_rad=None, motor_output_authorized=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("label", choices=cal.SEGMENTS)
    parser.add_argument("pairs", nargs="+", help="下倾角度数:Position弧度；后下方加“后”，三次角度用英文逗号隔开")
    parser.add_argument("--nominal", action="store_true", help="仅复算名义角，不是假定它已经实测")
    args = parser.parse_args()
    try:
        report = assess(**vars(args))
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if report["issues"] else 0  # 0 仅表示数值相符；不验证设备、使能状态或同步性。


if __name__ == "__main__":
    raise SystemExit(main())
