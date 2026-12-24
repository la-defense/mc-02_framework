"""Infantry 存量数据离线复算。仅从文件和内存读入，不导入串口驱动。所有位置原码均为模拟。"""
from __future__ import annotations

import argparse
from collections import Counter
import contextlib
import csv
import io
import itertools
import json
import math
from pathlib import Path
import sys
import tempfile

HERE = Path(__file__).resolve().parent
OBS = HERE.parent / "MC02-0178-leg-observation-evidence"
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))
from tools.wheel_leg import hip_calibration as cal, hip_feedback as rx, hip_listen as listen

# 下列符号和偏置仅用于反向造数，不来自装配，不得作为驱动参数。数值故意各不相同。
PLANTED = {"LF": (1, -1.23), "RF": (-1, 0.42), "RB": (1, 2.91), "LB": (-1, -3.14)}
RAD = math.radians
DEG = math.degrees


def check(condition, message):
    if not condition:
        raise ValueError(message)


def projected(points, pair):
    """像素向右为正、向下为 0；只比较投影，不假设相机与杆的运动平面正交。"""
    (u, v), (x, y) = (points[k] for k in pair)
    return math.atan2(x-u, y-v)


def code(p):
    """将假设的协议位置量化到 16 位；禁止饱和裁剪掩盖超量程。"""
    check(-12.5 <= p <= 12.5, "模拟值超量程")
    return round((p + 12.5) * 65535 / 25)


def packet(motor, p):
    """内存中的接收包：失能、高低字节位置、速度和扭矩中点，以及两个虚拟温度。"""
    payload = bytes([motor]) + code(p).to_bytes(2, "big") + bytes.fromhex("80 08 00 19 1a")
    return bytes.fromhex("aa 11 08") + motor.to_bytes(4, "little") + payload + b"\x55"


def virtual_axis(label, q, anchor):
    """沿相对首姿态的近支产生连续虚拟轴角。未知真实轴端时绝不能使用此换算生成实车参数。"""
    s, b = PLANTED[label]
    return (anchor + cal.wrap(q - anchor) - b) / s


def project_checks(obs):
    """检查手工标注中的遮挡和投影差，用纯模拟 p 测试小幅变化会不会被误判成有效方向。"""
    hand = {p["frame"]: p for p in obs["video"]["hand_landmarks_px"]}
    visible = {i: p for i, p in hand.items() if p["W"] is not None}
    check(len(visible) == 8, "可见轮心数量已变化")
    gaps = [abs(DEG(cal.wrap(projected(p, "HU") - projected(p, "KW")))) for p in visible.values()]
    output = dict(keyframes=len(hand), visible_w=len(visible), hidden_w=sorted(set(hand) - set(visible)),
                  max_hu_kw_gap_deg=round(max(gaps), 4))
    left = obs["photo_1"]["landmarks_px"]
    output["left_hu_kw_gap_deg"] = round(abs(DEG(cal.wrap(projected(left, "HU") - projected(left, "KW")))), 4)
    for pair, label in (("HK", "RB"), ("KW", "RF")):
        angles = [projected(visible[i], pair) for i in (60, 84, 0)]
        output[f"{pair}_60_to_84_abs_deg"] = round(abs(DEG(cal.wrap(angles[1] - angles[0]))), 4)
        test = [(virtual_axis(label, q, angles[0]), q) for q in angles]
        try:
            cal.fit(test)
        except ValueError as e:
            verdict = str(e)
        else:
            verdict = "passed_screen_only"
        output[f"{pair}_synthetic_p_screen"] = verdict
    check(output["HK_synthetic_p_screen"] == "insufficient_travel", "未拦住变化太小的大腿角")
    check(output["KW_synthetic_p_screen"] == "passed_screen_only", "小腿独立筛查出错")
    return visible, output


def video_replay():
    """连续 69 帧 K→W 投影角通过虚拟 RF 位置编码再解码；只测跨界与数值往返。"""
    table = rx.profiles()
    parser = listen.SerialFrames()
    previous = None
    previous_p = None
    crossings = []
    errors = []
    angle_errors = []
    with (OBS / "right-wrap.csv").open(encoding="utf-8-sig", newline="") as f:
        for offset, row in enumerate(csv.DictReader(f)):
            i = int(row["frame"])
            check(i == 60 + offset, "视频点不连续")
            points = {k: tuple(float(row[f"{k}_{axis}_px"]) for axis in "uv") for k in "KW"}
            phi = projected(points, "KW")
            if previous is None:
                continuous = phi
            else:
                raw = phi - previous
                step = cal.wrap(raw)
                continuous += step
                if abs(raw) > math.pi:
                    crossings.append([i-1, i, round(DEG(raw), 4), round(DEG(step), 4)])
            frame, = parser.feed(packet(2, continuous), round(offset * 1_000_000 / 30))
            reason, value = rx.decode(frame, table)
            check(reason == "candidate" and value["label"] == "RF", "虚拟 RF 包解码失败")
            p = value["p_rad"]
            angle_errors.append(abs(p-continuous))
            if previous_p is not None:
                errors.append(abs((p - previous_p) - step))
            previous_p, previous = p, phi
    check(len(angle_errors) == 69 and len(crossings) == 3 and not parser.finish(), "跨界形态变化")
    check(max(angle_errors) <= 12.5 / 65535 and max(errors) <= 25 / 65535, "位置量化误差超限")
    return dict(virtual_samples=len(angle_errors), crossing_frames_raw_and_short_deg=crossings,
                max_quantization_deg=round(DEG(max(angle_errors)), 6),
                max_step_error_deg=round(DEG(max(errors)), 6))


def cad_inputs(cad, visible):
    """只把 CAD 局部坐标和视频角当作测试数字。A/B/C 不是实拍的双腿同时姿态。"""
    pts = {k: next(p["axes"][k]["YZ_mm"] for p in cad["parts"] if k in p["axes"]) for k in "HKW"}

    def axis(pair, expected):
        (y, z), (y1, z1) = (pts[k] for k in pair)
        # CAD 的 Y、−Z 暂代量具的前向和下向；这不建立 CAD 到车体的真实坐标变换。
        return cal.angle_from_offsets(y1-y, z-z1, expected)

    alpha, beta = axis("HK", 210), axis("KW", 250)
    result = {}
    for pose, i, a, b in (("A", 0, 0, 0), ("B", 300, 33, -29), ("C", 105, 16, -9)):
        result[pose] = {"LB": cal.wrap(alpha + RAD(a)), "LF": cal.wrap(beta + RAD(b)),
                        "RB": projected(visible[i], "HK"), "RF": projected(visible[i], "KW")}
    return result


class MemoryPort:
    """以原始接收字节和虚拟时钟走完整记录入口。无串口句柄，也没有发送方法。"""
    def __init__(self, packets):
        self.ns = 0
        self.chunks = iter((20_000 + 40_000*i + delay, chunk) for i in range(25)
                           for delay, chunk in ((0, packets[:7]), (200, packets[7:37]), (600, packets[37:])))

    def read(self):
        us, payload = next(self.chunks, (1_000_000, b""))
        self.ns = us * 1000
        return payload


def mock_capture(path, angles, initial):
    """每种姿态模拟 25 批四台静止帧；一个批次跨 3 次读取，包含半包和连包。"""
    path.mkdir()
    data = b"".join(packet(motor, virtual_axis(label, angles[label], initial[label]))
                    for label, motor, _ in rx.profiles().values())
    port = MemoryPort(data)
    with contextlib.redirect_stdout(io.StringIO()):
        summary = listen.collect(port.read, path, 1, 60_000, "MEMORY_ONLY", clock=lambda: port.ns)
    check(summary["origin"] == "synthetic_replay" and summary["candidate_static_window"], "虚拟采集未通过")
    check(summary["counts"] == {"candidate": 100} and not summary["motor_output_authorized"], "帧数或输出标志异常")
    return summary


def synthetic_table(out, angles):
    """从真实空表复制行头和 ID；只有这份明确标成模拟的副本包含人工 p、q。"""
    blank = cal.read_table(OBS / "reference-poses.csv")
    dest = out / "SYNTHETIC-ONLY.csv"
    refs = {}
    with dest.open("x", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=cal.HEADER)
        writer.writeheader()
        for pose, values in angles.items():
            summary = mock_capture(out / pose, values, angles["A"])
            refs[pose] = {}
            for label, q in values.items():
                r = summary["hips"][label]["reference"]
                refs[pose][label] = r["p_rad"]
                writer.writerow({**blank[pose, label], "同步时刻_us": r["rx_us"], "反馈原值": r["p_code"],
                                 "原值单位": "u16", "反馈轴端": "输出轴", "连续输出轴角p_rad": r["p_rad"],
                                 "车体系杆角q_rad": q, "角度测量依据": "纯模拟：CAD 数字或图像投影",
                                 "备注": "SYNTHETIC ONLY，非实车角度或反馈"})
    return dest, refs


def wheel(alpha, beta):
    """理想平面轮心相对 H 的前向、下向分量，单位 mm。这里仅评估数值传递。"""
    return (210*math.sin(alpha) + 250*math.sin(beta), 210*math.cos(alpha) + 250*math.cos(beta))


def mock_ruler(out, angles):
    """对相同测试角构造整毫米读数，从六行量距副本重建十二条配对，验证免拍照路径。"""
    ruler = out / "SYNTHETIC-RULER.csv"
    dest = out / "SYNTHETIC-RULER-PAIRS.csv"
    with (HERE / "ruler-poses.csv").open(encoding="utf-8-sig", newline="") as f, ruler.open(
            "x", encoding="utf-8", newline="") as saved:
        reader = csv.DictReader(f)
        check(tuple(reader.fieldnames) == cal.RULER_HEADER, "量距表头有误")
        writer = csv.DictWriter(saved, fieldnames=cal.RULER_HEADER)
        writer.writeheader()
        for row in reader:
            check(not any(row[k] for k in cal.RULER_HEADER[2:]), "不能覆盖已有量具输入")
            prefix = "L" if row["腿侧"] == "左" else "R"
            for link, motor, length in (("HK", "B", 210), ("KW", "F", 250)):
                q = angles[row["姿态编号"]][prefix + motor]
                row[link+"前向差_mm"] = round(length * math.sin(q))
                row[link+"下向差_mm"] = round(length * math.cos(q))
            writer.writerow({**row, "车体基准和量具": "纯模拟，整毫米取整", "同步确认": "是", "反馈轴端": "输出轴"})
    cal.make_pose_table(ruler, out, dest)
    result = cal.assess(dest, out)
    fits = result["candidates"]
    check(fits and result["origin"] == "synthetic_replay" and result["entered_pq"] == 12, "量距还原失败")
    check(all(fits[k]["sign"] == PLANTED[k][0] for k in PLANTED), "量距方向判断错误")
    return round(max(abs(DEG(f["holdout_error_rad"])) for f in fits.values()), 6)


def ruler_sweep(angles, refs):
    """不用相机：给每一段的前向差、下向差分别加 ±e mm。枚举端点组合，不能解释为实车通过率。"""
    summary = []
    for e in (1, 2, 3):
        reasons = Counter()
        errors = []
        for label, (sign, _) in PLANTED.items():
            length = 210 if label.endswith("B") else 250
            # 三个姿态，每个姿态有两个带符号差值，一条通道共有 2^6 = 64 个角点。
            for delta in itertools.product((-e, e), repeat=6):
                points = []
                try:
                    for j, pose in enumerate("ABC"):
                        q = angles[pose][label]
                        x = length * math.sin(q) + delta[2*j]
                        down = length * math.cos(q) + delta[2*j+1]
                        points.append((refs[pose][label], cal.angle_from_offsets(x, down, length)))
                    fit = cal.fit(points)
                except ValueError as exc:
                    reasons[str(exc)] += 1
                else:
                    check(fit["sign"] == sign, "量具误差造成符号误判")
                    errors.append(abs(DEG(fit["holdout_error_rad"])))
        summary.append(dict(component_error_mm=e, accepted=len(errors), rejected=dict(reasons),
                            max_accepted_holdout_error_deg=round(max(errors), 5) if errors else None))
    return summary


def evaluate_mock(out, visible, angles):
    """用 C 复核四路符号、偏置和轮心。另把 RF 的 C 误换成 HU，确认错误不会被拟合吸收。"""
    table, refs = synthetic_table(out, angles)
    result = cal.assess(table, out)
    fits = result["candidates"]
    check(fits and result["origin"] == "synthetic_replay" and not result["motor_output_authorized"], "模拟拟合失败")
    predicted = {}
    errors = []
    offsets = []
    for label, f in fits.items():
        s, b = PLANTED[label]
        check(f["sign"] == s, "未还原植入方向")
        offsets.append(abs(DEG(cal.wrap(f["intercept_rad"] - b))))
        errors.append(abs(DEG(f["holdout_error_rad"])))
        predicted[label] = f["sign"] * refs["C"][label] + f["intercept_rad"]
    distances = [math.dist(wheel(predicted[i], predicted[j]), wheel(angles["C"][i], angles["C"][j]))
                 for i, j in (("LB", "LF"), ("RB", "RF"))]
    check(max(offsets) < DEG(12.5/65535) and max(errors) < DEG(25/65535), "拟合超出量化误差预算")

    wrong = [(refs[k]["RF"], angles[k]["RF"]) for k in ("A", "B")]
    wrong.append((refs["C"]["RF"], projected(visible[105], "HU")))
    try:
        cal.fit(wrong)
    except ValueError as exc:
        check(str(exc) == "holdout_error", "应由独立 C 拦截")
    else:
        raise ValueError("误把辅助点当作轮心方向后仍通过复核")
    return dict(kind=result["origin"], poses=3, rx_frames=300, planted_signs_recovered=4,
                max_intercept_error_deg=round(max(offsets), 6), max_holdout_error_deg=round(max(errors), 6),
                max_ideal_wheel_error_mm=round(max(distances), 6),
                wrong_reference_C_gap_deg=round(abs(DEG(cal.wrap(wrong[-1][1] - angles["C"]["RF"]))), 4),
                wrong_reference_result="holdout_error", rounded_mm_holdout_max_deg=mock_ruler(out, angles),
                ruler_corner_cases=ruler_sweep(angles, refs))


def run(out):
    """原表应因无真实配对而拒绝；模拟记录应通过。这两项必须同时满足。"""
    obs = json.loads((OBS / "observations.json").read_text(encoding="utf-8"))
    cad = json.loads((OBS / "cad-axes.json").read_text(encoding="utf-8"))
    check(all(m["zero_rad"] is None and m["feedback_sign"] is None for m in obs["hips"]), "实车记录已有变化")
    real = cal.assess(OBS / "reference-poses.csv")
    check(real["entered_pq"] == 0 and real["candidates"] is None, "真实数据基线不再是空表")
    visible, projection = project_checks(obs)
    return {"existing_pose_table": real, "image_projections_not_body_angles": projection,
            "video_driven_virtual_RF": video_replay(),
            "four_simulated_channels": evaluate_mock(out, visible, cad_inputs(cad, visible))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="保留模拟接收记录的全新目录，默认使用临时目录")
    args = parser.parse_args()
    if args.out:
        args.out.mkdir(parents=True, exist_ok=False)
        summary = run(args.out)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            summary = run(Path(tmp))
    print(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
