"""按现场确认的单段方向，离线核对四髋静止记录。只读文件，不打开设备，不写入电机或配置。

每次只处理一个标签。例如 RB 表示右大腿 H→K。可以先只看一条向下记录，
也可用有依据的三个不同方向做独立复核。前偏、后偏只说明偏向，不代表具体角度。
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
from pathlib import Path

if __package__:
    from . import hip_calibration as cal
else:
    import hip_calibration as cal


# 方向均相对车体，从近端轴心指向远端轴心。词表不是允许行程，不要求到达水平或朝上。
DEGREES = {"下": 0, "前平": 90, "后平": -90, "上": 180}
for _angle in (15, 30, 45):
    DEGREES[f"前{_angle}"] = _angle
    DEGREES[f"后{_angle}"] = -_angle
TILTS = {"前偏": 1, "后偏": -1}  # 远端仍在近端下方。只知道相对竖直偏向车头还是车尾。


def read_windows(root, label, tags):
    """每个标签都要有独立静止片段。四路仍一起检查，但不给没有对齐的其他杆段补角度。"""
    root = Path(root).resolve()
    if label not in cal.SEGMENTS or not 1 <= len(tags) <= 4:
        raise ValueError("invalid_label_or_count")
    used, origins, readings = set(), set(), []
    for tag in tags:
        name, _, direction = tag.partition("=")
        if not name or (direction not in DEGREES and direction not in TILTS):
            raise ValueError("unknown_direction_or_folder")
        folder = (root / name).resolve()
        if folder.parent != root or folder.name != name:
            raise ValueError("not_capture_subdirectory")
        origin, refs = cal.load_window(folder)  # 复核原码、收包时间、采集摘要和四路静止窗口。
        origins.add(origin)
        summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        digest = summary["raw_sha256"]
        if digest in used:
            raise ValueError("reused_recording")  # 换文件夹名不能把同一组字节和时刻算成另一次复测。
        used.add(digest)
        readings.append(dict(folder=name, raw_sha256=digest, direction=direction,
                             q_deg=DEGREES.get(direction), **refs[label]))
    if len(origins) != 1:
        raise ValueError("mixed_origins")
    if readings[0]["q_deg"] is None:
        raise ValueError("known_reference_required")
    return origins.pop(), readings


def diagnose(readings, result):
    """按录入顺序保留首个基准，回到基准只查重复性，不把重复点当作独立的 C。"""
    first = readings[0]
    p0 = first["p_rad"]  # 已确认的连续输出轴反馈，单位 rad。协议量程不能当作机械回绕周期。
    q0 = math.radians(first["q_deg"])
    others = []
    for r in readings[1:]:
        if r["direction"] == first["direction"]:
            delta = abs(r["p_rad"] - p0)  # 不取短弧。相同姿态若反馈差整圈，也必须先查上电基准。
            if delta > cal.MAX_ERROR:
                raise ValueError("reference_shift")
            result["return_error_deg"] = math.degrees(delta)
        else:
            others.append(r)
    if not others:
        return
    if len(others) > 2:
        raise ValueError("too_many_directions")
    positions = [r["p_rad"] for r in readings]
    if max(positions) - min(positions) >= math.pi - cal.MAX_ERROR:
        raise ValueError("opposite_or_reset")
    second = others[0]
    dp = second["p_rad"] - p0
    if abs(dp) < cal.MIN_TRAVEL:
        raise ValueError("insufficient_travel")

    if any(r["q_deg"] is None for r in others):
        # 下 → 略偏 → 下：只能推断方向。绝不能给“略偏”任填 30° 再拿它验证传动比。
        if len(others) != 1:
            raise ValueError("mixed_reference_types")
        if first["direction"] != "下":
            raise ValueError("tilt_requires_down")
        if abs(dp) >= math.pi/2 - cal.MAX_ERROR:
            raise ValueError("tilt_not_oblique")
        expected = TILTS[second["direction"]]
        result["tentative_sign"] = expected if dp > 0 else -expected
        return

    points = [(r["p_rad"], math.radians(r["q_deg"])) for r in [first, *others]]
    dq = cal.wrap(points[1][1] - q0)
    # 整次试验只接受同一短行程。两点相隔半圈时，不能单靠这两个位置判断转向。
    if any(abs(cal.wrap(a[1] - b[1])) >= math.pi - cal.MAX_ERROR
           for a, b in itertools.combinations(points, 2)):
        raise ValueError("opposite_or_reset")
    if len(points) == 3:
        # 与原量距方案共用 A、B 计算和独立 C 复核；结果只能说明所选的这一台。
        result["candidate"] = cal.fit(points)
        return
    if abs(dq) < cal.MIN_TRAVEL:
        raise ValueError("insufficient_travel")
    if abs(abs(dq/dp) - 1) > cal.MAX_GAIN_ERROR:
        raise ValueError("unexpected_gain")
    if abs(abs(dq) - abs(dp)) > cal.MAX_ERROR:
        raise ValueError("ab_mismatch")
    result["tentative_sign"] = 1 if dq * dp > 0 else -1  # 只有两点，不输出拟合偏置。


def assess(root, label, tags, *, axis_confirmed=False, body_confirmed=False, synced=False, continuous=False):
    """外部条件未核清时只列出带时刻的协议值。没有确认时，不能由数据本身猜测轴端、基准或同步。"""
    origin, readings = read_windows(root, label, tags)
    ids = {key: motor_id for key, motor_id, _ in cal.feedback.profiles().values()}
    checks = dict(axis_confirmed=axis_confirmed, body_confirmed=body_confirmed, synced=synced, continuous=continuous)
    # 重上电前后可以先比较同一方向的原码差。不换算成杆角，也不能凭一个小差值声称轴端正确。
    base = readings[0]
    repeats = [r for r in readings[1:] if r["direction"] == base["direction"]]
    if len(repeats) > 1:
        raise ValueError("too_many_repeats")
    raw_delta = repeats[0]["p_code"] - base["p_code"] if repeats else None
    result = dict(label=label, segment=cal.SEGMENTS[label], configured_id=ids[label], origin=origin,
                  readings=readings, missing_confirmations=[k for k, v in checks.items() if v is not True],
                  repeat_delta_codes=raw_delta, tentative_sign=None, return_error_deg=None, candidate=None,
                  motor_output_authorized=False)
    if not result["missing_confirmations"]:
        diagnose(readings, result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="包含各次静止记录的目录")
    parser.add_argument("label", choices=cal.SEGMENTS, help="左大腿 LB、左小腿 LF、右大腿 RB、右小腿 RF")
    parser.add_argument("tags", nargs="+", help="片段名=方向，例如 A=下 B=后偏 R=下；方向：" +
                        "、".join([*DEGREES, *TILTS]))
    parser.add_argument("--axis-confirmed", action="store_true", help="已核实反馈为输出轴弧度")
    parser.add_argument("--body-confirmed", action="store_true", help="已用车架基准核对方向和杆段")
    parser.add_argument("--synced", action="store_true", help="各次对齐与对应记录同姿态，前后复查没有移位")
    parser.add_argument("--continuous", action="store_true", help="已核实跨片段的反馈基准一致、无复位跳变")
    args = parser.parse_args()
    try:
        report = assess(**vars(args))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if report["candidate"] is not None else 2


if __name__ == "__main__":
    raise SystemExit(main())
