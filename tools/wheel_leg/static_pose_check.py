"""离线检查同姿态的两次或三次 Position 抄数。独立尺量可跳过。不打开设备，不发指令。"""
import argparse
import json
import math
from pathlib import Path

if __package__:
    from . import compare_kinematics as cross, hip_feedback, leg_kinematics as ref
else:
    import compare_kinematics as cross
    import hip_feedback
    import leg_kinematics as ref


def geometry(mode, first, second):
    """尺量用 mm、度。只处理轮轴在髋轴下方的弯腿姿态；前偏为正。"""
    ref._check_numbers(first, second)
    if mode == "rods":
        if max(abs(first), abs(second)) > 180:
            raise ValueError("杆角从正下起算，向前为正，范围为 ±180°")
        return dict(alpha_deg=first, beta_deg=second)
    if mode == "offset":
        x, down = first, second
        length = math.hypot(x, down)
        swing = math.degrees(math.atan2(x, down))  # atan2 的第二项是向下分量。
    else:
        length = first
        if mode in ("front", "back") and 0 < second <= 90:
            # 水平仪给出尺与车架水平线的夹角，而程序从正下开始量。
            swing = (90 - second) * (1 if mode == "front" else -1)
        elif mode == "polar" and abs(second) < 90:
            swing = second
        else:
            raise ValueError("尺与水平线夹角应在 (0,90]°，或给出从正下起算的有向摆角")
        x = length * math.sin(math.radians(swing))
        down = length * math.cos(math.radians(swing))
    low, high = abs(ref.THIGH - ref.SHANK) * 1000, (ref.THIGH + ref.SHANK) * 1000
    if down <= 0 or not low < length < high:
        raise ValueError("请复核单位和轴心，选轮心低于髋轴且两杆不共线的姿态")
    return dict(forward_mm=x, down_mm=down, length_mm=length, swing_deg=swing)


def _cross_check(library, positions, model):
    """同一组数据另走 C 正解，阈值只限程序间的数值差。"""
    api = cross.host_library(Path(library))
    pose = cross.Pose()
    if positions is None:
        # 断电量角时只检验几何，给 C 正解直传两个实测杆角，不倒造 Position。
        q = cross.Angles(model["alpha_rad"], model["beta_rad"])
    else:
        channels = json.loads(ref.ZERO_FILE.read_text(encoding="utf-8"))["channels"]
        pair = [cross.Position(channels[k]["id"], channels[k]["sign"], v, channels[k]["p0_rad"])
                for k, v in positions.items()]
        q = cross.Angles()
        if api.WheelLegAnglesFromPositions(*pair, q) != cross.OK:
            raise ValueError("C 位置换算失败")
    if api.WheelLegForward(q, pose) != cross.OK:
        raise ValueError("C 正解未返回普通姿态")
    for obj, names in ((q, ("alpha_rad", "beta_rad")), (pose, ("x_m", "z_m", "length_m", "swing_rad"))):
        for name in names:
            if not math.isclose(getattr(obj, name), model[name], rel_tol=0, abs_tol=1e-12):
                raise ValueError(f"C 与 Python 不一致：{name}")


def _prediction(model):
    """显示角度用度，距离用毫米。"""
    # 现场往下记正值，固件 z 往上为正。电机换算的杆角不折回一圈，以免掩盖位置跳变。
    return dict(alpha_deg=math.degrees(model["alpha_rad"]), beta_deg=math.degrees(model["beta_rad"]),
                forward_mm=1000 * model["x_m"], down_mm=-1000 * model["z_m"],
                length_mm=1000 * model["length_m"], swing_deg=math.degrees(model["swing_rad"]))


def _residual(model, measured):
    """有实测的分量才计算预测减实测；两段杆角不能充当独立的轮心实测。"""
    pred = _prediction(model)
    diff = {key: pred[key] - value for key, value in measured.items()}
    if "swing_deg" in measured:
        diff["swing_deg"] = math.remainder(diff["swing_deg"], 360)  # 摆角取最短方向差。
        diff["wheel_distance_mm"] = math.hypot(diff["forward_mm"], diff["down_mm"])
    return dict(prediction=pred, difference=diff)


def _positions_in_range(values):
    for value in values:
        ref._check_numbers(value)
        if abs(value) > 12.5:
            raise ValueError("请抄 Position 的 rad 数值，核对 ±12.5 rad 量程")


def _estimate(positions, library):
    model = ref.estimate(positions)
    if model["singular"]:
        raise ValueError("预测两杆共线，不能据此判断弯曲方向")
    if library is not None:
        _cross_check(library, positions, model)
    return model


def preview_pair(positions, library=None):
    """仅有两张同姿态截图时，假定旧参考仍适用。结果不能用于标定或实测精度统计。"""
    model = _estimate(positions, library)
    a, b = model["alpha_rad"], model["beta_rad"]
    branch = 1 if math.sin(b - a) > 0 else -1  # 本次读数对应的弯曲方向，不固定为某一侧。
    other, _ = ref.inverse(model["x_m"], model["z_m"], -branch)  # 同一轮心还可对应另一种膝位置。
    thigh_mm = 1000 * ref.THIGH
    predicted = dict(_prediction(model), knee_forward_mm=thigh_mm * math.sin(a),
                     knee_down_mm=thigh_mm * math.cos(a))
    predicted["wheel_forward_mm"] = predicted.pop("forward_mm")
    predicted["wheel_down_mm"] = predicted.pop("down_mm")
    return dict(positions_rad=positions, assumption="pre_restart_estimates_still_apply",
                conditional_prediction=predicted, branch=branch,
                other_branch_knee_forward_mm=thigh_mm * math.sin(other),
                reference_verified=False, synchronized_feedback_proven=False,
                independent_endpoint=False, repeat_delta_rad=None, difference=None,
                c_checked=library is not None, qualified_for_calibration=False,
                approved_offset_rad=None, motor_output_authorized=False)


def display(side, before, shank, after, *, fixed=False, fresh_disabled=False,
            reference_checked=False, library=None):
    """先看后侧电机，切到前侧，再复读后侧。三次均为 rad，复读不能证明同步或轮心精度。"""
    if side not in ("R", "L"):
        raise ValueError("请选择右腿 R 或左腿 L")
    _positions_in_range((before, shank, after))
    back, front = side + "B", side + "F"
    delta = after - before  # 保留原始差，不能把相差一圈误判成复读一致。
    facts = dict(fixed=fixed, fresh_disabled=fresh_disabled, reference_checked=reference_checked)
    missing = [key for key, value in facts.items() if value is not True]
    # 沿用原始帧的静止极差作单向拦截。即使没有超出，也不证明前侧没动过。
    if abs(delta) > hip_feedback.MAX_SPREAD_RAD:
        missing.append("repeat_spread")
    result = dict(id_order=[ref.LABELS[k] for k in (back, front, back)],
                  positions_rad=[before, shank, after], repeat_delta_rad=delta,
                  repeat_limit_rad=hip_feedback.MAX_SPREAD_RAD, unconfirmed=missing,
                  first_prediction=None, repeat_prediction=None, repeat_effect_mm=None,
                  independent_endpoint=False, difference=None, c_checked=False,
                  synchronized_feedback_proven=False, motor_output_authorized=False,
                  qualified_for_calibration=False, approved_offset_rad=None)
    if missing:
        return result
    # 只替换复读的后侧位置，保留两个结果。两者之差是输入变化的影响，并非实测轮心误差。
    a = _prediction(_estimate({back: before, front: shank}, library))
    b = _prediction(_estimate({back: after, front: shank}, library))
    effect = math.hypot(a["forward_mm"] - b["forward_mm"], a["down_mm"] - b["down_mm"])
    return dict(result, first_prediction=a, repeat_prediction=b, repeat_effect_mm=effect,
                c_checked=library is not None)


def compare(positions, mode, first, second, *, fixed=False, fresh_disabled=False,
            reference_checked=False, library=None, link_angles=None):
    """只比较满足条件的数据。人工分次抄数不能证明两帧同步。"""
    measured = geometry(mode, first, second)
    if not (set(positions) <= {"LB", "LF"} or set(positions) <= {"RB", "RF"}):
        raise ValueError("一次只核对同一条腿，右 RB/RF 或左 LB/LF")
    _positions_in_range(positions.values())
    facts = dict(pair=len(positions) == 2, fixed=fixed, fresh_disabled=fresh_disabled,
                 reference_checked=reference_checked)
    missing = [key for key, value in facts.items() if value is not True]
    result = dict(positions_rad=positions, mode=mode, measured=measured, unconfirmed=missing,
                  independent_endpoint=mode != "rods", prediction=None, difference=None,
                  synchronized_feedback_proven=False, c_checked=False, motor_output_authorized=False,
                  qualified_for_calibration=False, approved_offset_rad=None, mechanical=None)
    if link_angles is not None:
        if mode == "rods" or len(link_angles) != 2:
            raise ValueError("断电几何核对需要两段杆角以及另量的轮心位置")
        rods = geometry("rods", *link_angles)
        result["link_angles_deg"] = rods
        if fixed is True:
            a, b = map(math.radians, link_angles)  # 两段都相对车架，与膝关节夹角无关。
            links = dict(alpha_rad=a, beta_rad=b, **ref.forward(a, b))
            if links["singular"]:
                raise ValueError("实测两杆共线，请改用弯腿记录")
            if library is not None:
                _cross_check(library, None, links)
            result["mechanical"] = dict(uses_positions=False, c_checked=library is not None,
                                        **_residual(links, measured))
    if missing:  # 缺电机数据不抹去已有的断电几何核对。
        return result
    model = _estimate(positions, library)
    return dict(result, c_checked=library is not None, **_residual(model, measured))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    for tag, motor in ref.LABELS.items():
        parser.add_argument("--" + tag.lower(), type=float, dest=tag, help=f"ID {motor} Position (rad)")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--preview-pair", action="store_true", help="仅两张同姿态截图，假设旧参考未变，条件试算")
    group.add_argument("--right", nargs=3, type=float, metavar=("RB", "RF", "RB2"), help="右腿 3→2→3 (rad)")
    group.add_argument("--left", nargs=3, type=float, metavar=("LB", "LF", "LB2"), help="左腿 4→1→4 (rad)")
    modes = dict(front="前下方：直距 mm、与水平线夹角 °", back="后下方：直距 mm、与水平线夹角 °",
                 polar="直距 mm、从正下向前为正的摆角 °", offset="前向差 mm、下向差 mm",
                 rods="从正下向前为正的大腿角、小腿角 °；只核对杆角")
    for name, help_text in modes.items():
        group.add_argument("--" + name, nargs=2, type=float, help=help_text)
    parser.add_argument("--link-angles", nargs=2, type=float, help="另量两杆有向角 °，配合独立轮心尺量核对几何")
    parser.add_argument("--fixed", action="store_true", help="测量和读数全程同一固定姿态")
    parser.add_argument("--fresh-disabled", action="store_true", help="两路均未使能且反馈在更新")
    parser.add_argument("--reference-checked", action="store_true", help="两路位置基准与原记录一致")
    parser.add_argument("--library", help="本地构建的主机 C 库路径")
    args = vars(parser.parse_args())
    positions = {k: args[k] for k in ref.LABELS if args[k] is not None}
    options = {k: args[k] for k in ("fixed", "fresh_disabled", "reference_checked", "library")}
    try:
        if args["preview_pair"]:
            if args["link_angles"] or args["fixed"] or args["fresh_disabled"] or args["reference_checked"]:
                parser.error("两张截图的试算只输入同侧位置，不接受额外标记")
            report = preview_pair(positions, args["library"])
        elif args["right"] or args["left"]:
            if positions or args["link_angles"]:
                parser.error("三次抄数和单独的反馈、尺量参数请分开输入")
            side = "R" if args["right"] else "L"
            report = display(side, *(args["right"] or args["left"]), **options)
        else:
            mode = next(name for name in modes if args[name] is not None)
            report = compare(positions, mode, *args[mode], link_angles=args["link_angles"], **options)
    except (ValueError, OSError, KeyError, AttributeError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    if args["preview_pair"]:
        return 0  # 仅完成条件试算，未验证重启后的位置基准。
    if not positions and report.get("mechanical") is not None:
        return 0  # 只要求断电几何时，单独给出机械差值即可。
    return 2 if report["unconfirmed"] else 0  # 0 仅表示完成计算，不表示实车通过。


if __name__ == "__main__":
    raise SystemExit(main())
