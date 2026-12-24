"""离线核对四髋三姿态表。只给出 q = s·p + b 的候选关系，不改配置或电机零点。"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

if __package__:
    from . import hip_feedback as feedback, hip_listen
else:
    import hip_feedback as feedback
    import hip_listen


HEADER = ("姿态编号", "用途", "电机标签", "配置ID", "杆段", "同步时刻_us", "反馈原值",
          "原值单位", "反馈轴端", "连续输出轴角p_rad", "车体系杆角q_rad", "角度测量依据", "备注")
SEGMENTS = {"LB": "大腿（左）", "LF": "小腿（左）", "RB": "大腿（右）", "RF": "小腿（右）"}
POSES = {"A": "拟合", "B": "拟合", "C": "独立复核"}
RULER_HEADER = ("姿态编号", "腿侧", "HK前向差_mm", "HK下向差_mm", "KW前向差_mm",
                "KW下向差_mm", "车体基准和量具", "同步确认", "反馈轴端")
# 用于本次离线筛查的经验门槛，不是实车精度、行程或控制参数。
MIN_TRAVEL = math.radians(12)  # A、B 过近时，两个读数的差值会被测量误差支配。
MIN_HOLDOUT = math.radians(4)  # C 不能与拟合中的任一点重合。
MAX_ERROR = math.radians(2)  # 超出角度预算时复核测量，不用自由斜率吸收误差。
MAX_GAIN_ERROR = 0.10  # 仅适用于已确认的 19:19 外链和已换算的输出轴角。
MAX_SKEW_US = 20_000  # 四路所引帧的主机时差；不能借此认定外部量具与电机已同步。


def wrap(angle):
    """仅对方向和角差取短弧；不能把协议的 ±12.5 rad 当作编码器回绕周期。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_from_offsets(forward_mm, down_mm, length_mm):
    """无相机时，按车体基准量一段杆两轴心的前向差和下向差。拒绝零长度或明显量错点。"""
    if not all(math.isfinite(v) for v in (forward_mm, down_mm, length_mm)) or length_mm <= 0:
        raise ValueError("invalid_offsets")
    # 同一侧平面内的两投影应还原到轴心距。2% 是录入粗筛值，不能用它证明杆角精度。
    if abs(math.hypot(forward_mm, down_mm) / length_mm - 1) > 0.02:
        raise ValueError("unexpected_length")
    return math.atan2(forward_mm, down_mm)


def fit(points):
    """传入已核对的 A/B/C 三个 (p,q)，单位 rad。仅以 A、B 识别符号与偏置，C 永不参与拟合。"""
    (pa, qa), (pb, qb), (pc, qc) = points
    if not all(math.isfinite(x) for pair in points for x in pair):
        raise ValueError("not_finite")
    if any(abs(q) > math.pi for _, q in points):
        raise ValueError("q_not_principal_rad")
    # 本轮只支持同一连续分支内的小范围标定。半圈附近无法只凭三次静止读数判定转向。
    if max(pa, pb, pc) - min(pa, pb, pc) >= math.pi - MAX_ERROR:
        raise ValueError("p_wrap_or_reset")
    dp = pb - pa  # p 已是输出轴连续角，不再除以 9。
    dq = wrap(qb - qa)  # 杆角 q 的表示可跨过 ±π。
    if min(abs(dp), abs(dq)) < MIN_TRAVEL:
        raise ValueError("insufficient_travel")
    slope = dq / dp  # 用实测斜率检查是否确实接近 1:1，不把它当作任意可调的传动比。
    if abs(abs(slope) - 1) > MAX_GAIN_ERROR:
        raise ValueError("unexpected_gain")
    s = 1 if slope > 0 else -1
    if abs(wrap(dq - s * dp)) > MAX_ERROR:
        raise ValueError("ab_mismatch")
    if min(abs(pc-pa), abs(pc-pb), abs(wrap(qc-qa)), abs(wrap(qc-qb))) < MIN_HOLDOUT:
        raise ValueError("holdout_not_independent")
    ba = wrap(qa - s * pa)
    bb = wrap(qb - s * pb)
    b = wrap(ba + wrap(bb - ba) / 2)  # 两个偏置沿短弧取中点，避免 +179°、−179° 被平均成 0°。
    error = wrap(s * pc + b - qc)  # C 相对独立实测的有符号预测误差。
    if abs(error) > MAX_ERROR:
        raise ValueError("holdout_error")
    return dict(sign=s, intercept_rad=b, diagnostic_gain=slope, holdout_error_rad=error)


def read_table(path):
    """按原三姿态表读取；缺行、重复行、串腿、错填杆段一律不补值。"""
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        rows = csv.DictReader(f)
        if tuple(rows.fieldnames or ()) != HEADER:
            raise ValueError("bad_pose_header")
        ids = {label: str(motor_id) for label, motor_id, _ in feedback.profiles().values()}
        data = {}
        for row in rows:
            if None in row or None in row.values():
                raise ValueError("bad_pose_row")
            pose, label = row["姿态编号"], row["电机标签"]
            if (pose, label) in data or pose not in POSES or label not in SEGMENTS:
                raise ValueError("invalid_or_duplicate_pose")
            if (row["用途"], row["配置ID"], row["杆段"]) != (POSES[pose], ids[label], SEGMENTS[label]):
                raise ValueError("pose_mapping_mismatch")
            data[pose, label] = row
    if len(data) != len(POSES) * len(SEGMENTS):
        raise ValueError("incomplete_table")
    return data


def load_window(folder):
    """重读派生 CSV，核对配置和原帧摘要。非静止、断流、解析异常的片段不参与拟合。"""
    raw = folder / "frames.csv"
    meta = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    if meta["origin"] not in {"dm_usb2can_serial_rx", "csv_replay", "synthetic_replay"}:
        raise ValueError("unknown_source")
    if (meta["raw_sha256"] != hashlib.sha256(raw.read_bytes()).hexdigest() or
            meta["config_sha256"] != hashlib.sha256(feedback.source.DEFAULT_INPUT.read_bytes()).hexdigest()):
        raise ValueError("source_changed")
    if meta["origin"] != "csv_replay" or (folder / "capture.json").exists():
        hip_listen.verify_capture(folder, meta)
    result = feedback.analyze(feedback.read_csv(raw), meta["duration_us"], meta["max_age_us"],
                              stream_issues=meta["stream_issues"])
    if not result["candidate_static_window"] or not meta["candidate_static_window"]:
        raise ValueError("not_static_window")
    refs = {label: hip["reference"] for label, hip in result["hips"].items()}
    times = [r["rx_us"] for r in refs.values()]
    if max(times) - min(times) > MAX_SKEW_US:
        raise ValueError("reference_skew")
    return meta["origin"], refs


def make_pose_table(ruler, captures, destination):
    """从 6 行量距记录生成独立的 12 行三姿态表。先查采集来源与全部字段，不写入原表。"""
    ids = {label: motor_id for label, motor_id, _ in feedback.profiles().values()}
    windows = {pose: load_window(Path(captures) / pose) for pose in POSES}
    if len({origin for origin, _ in windows.values()}) != 1:
        raise ValueError("mixed_origins")
    seen, rows = set(), []
    with Path(ruler).open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if tuple(reader.fieldnames or ()) != RULER_HEADER:
            raise ValueError("bad_ruler_header")
        for r in reader:
            if None in r or None in r.values():
                raise ValueError("bad_ruler_row")
            pose, side = r["姿态编号"], r["腿侧"]
            if pose not in POSES or side not in ("左", "右") or (pose, side) in seen:
                raise ValueError("invalid_ruler_pose")
            seen.add((pose, side))
            if r["同步确认"] != "是" or r["反馈轴端"] != "输出轴" or not r["车体基准和量具"].strip():
                raise ValueError("ruler_basis_not_confirmed")
            origin, refs = windows[pose]
            for link, suffix, length in (("HK", "B", 210), ("KW", "F", 250)):
                label = ("L" if side == "左" else "R") + suffix  # 两侧均是后电机带大腿、前电机带小腿。
                ref = refs[label]
                x = float(r[link+"前向差_mm"])
                down = float(r[link+"下向差_mm"])
                q = angle_from_offsets(x, down, length)  # 每一段均相对车身量，不使用相对膝角。
                rows.append((pose, POSES[pose], label, ids[label], SEGMENTS[label], ref["rx_us"],
                             ref["p_code"], "u16", r["反馈轴端"], ref["p_rad"], q, r["车体基准和量具"],
                             f"{origin}；{link} 前向差 {x} mm，下向差 {down} mm"))
    if len(seen) != 6:
        raise ValueError("incomplete_ruler_poses")
    with Path(destination).open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)


def verify_row(row, ref):
    """核对原始位置码与相对时间。轴端和量角依据需现场另行确认，程序无法从报文推断。"""
    if row["原值单位"] != "u16" or row["反馈轴端"] != "输出轴":
        raise ValueError("axis_or_unit_unconfirmed")
    if not row["角度测量依据"].strip():
        raise ValueError("angle_source_missing")
    if (int(row["同步时刻_us"]) != ref["rx_us"] or int(row["反馈原值"]) != ref["p_code"]):
        raise ValueError("raw_pair_mismatch")
    p, q = float(row["连续输出轴角p_rad"]), float(row["车体系杆角q_rad"])
    if not math.isfinite(p) or abs(p - ref["p_rad"]) > 1e-6:
        raise ValueError("p_not_from_position_code")
    return p, q


def assess(table, captures=None):
    """只有四台同时通过才返回整组候选。无记录时显式返回空值，不能用 0 替代未知角。"""
    rows = read_table(table)
    entered = sum(bool(r["连续输出轴角p_rad"].strip() and r["车体系杆角q_rad"].strip()) for r in rows.values())
    result = dict(entered_pq=entered, expected_pq=len(rows), origin=None, issues=[],
                  candidates=None, motor_output_authorized=False)
    if entered != len(rows):
        result["issues"].append("missing_pairs")
    if captures is None:
        result["issues"].append("no_capture_recordings")
    if result["issues"]:
        return result

    loaded = {pose: load_window(Path(captures) / pose) for pose in POSES}
    origins = {window[0] for window in loaded.values()}
    if len(origins) != 1:
        raise ValueError("mixed_origins")
    result["origin"] = origins.pop()
    candidates = {}
    for label in SEGMENTS:
        try:
            points = [verify_row(rows[pose, label], loaded[pose][1][label]) for pose in POSES]
            candidates[label] = fit(points)
        except ValueError as error:
            result["issues"].append(f"{label}:{error}")
    if not result["issues"]:
        result["candidates"] = candidates
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("table", type=Path, help="三姿态 CSV 副本；配合 --ruler 时为新输出的配对表")
    parser.add_argument("--ruler", type=Path, help="可选：用带符号的轴心差值代替拍照，需同时指定 --captures")
    parser.add_argument("--captures", type=Path, help="含 A、B、C 三个独立接收记录的父目录")
    args = parser.parse_args()
    try:
        if args.ruler:
            if args.captures is None:
                parser.error("量距表还需要对应的三次接收记录。")
            make_pose_table(args.ruler, args.captures, args.table)
        result = assess(args.table, args.captures)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if result["candidates"] is not None else 2


if __name__ == "__main__":
    raise SystemExit(main())
