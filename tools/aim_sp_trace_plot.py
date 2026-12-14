"""将相机联调的双向 SP 原始抓包画成目标／实测角度图，并保存可复算的误差摘要。

输入是串口透明代理写出的 JSONL：每行含 direction、time_ns、hex。DAP 行与停机环可选；
只有 DAP 同时确认回中完成和云台许可时，才计算跟踪误差。脚本只读文件，不连接 MCU。
"""

from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import math
import statistics
import struct
from pathlib import Path


FRAME = {"pc_to_mcu": (29, "<2sB6fH"), "mcu_to_pc": (43, "<2sB4f5fHH")}


def crc16_sp(data: bytes) -> int:
    """独立逐位核对 SP 的 CRC16；结果按低字节在前写入帧尾。"""
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8408 if value & 1 else 0)
    return value


def read_wire(path: Path) -> tuple[list[dict], list[dict], dict]:
    """按方向接续跨块数据；坏帧计数留在摘要中，后续完整帧仍可画图。"""
    buffers = {name: bytearray() for name in FRAME}
    frames = {name: [] for name in FRAME}
    integrity = {name: {"discarded_bytes": 0, "crc_errors": 0, "nonfinite_frames": 0,
                        "trailing_bytes": 0} for name in FRAME}
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        chunk = json.loads(line)
        direction = chunk["direction"]
        if direction not in FRAME:
            raise ValueError(f"第 {line_number} 行方向无效：{direction}")
        size, layout = FRAME[direction]
        buffers[direction].extend(bytes.fromhex(chunk["hex"]))
        while len(buffers[direction]) >= size:
            # 抓包可能从一帧中途开始；逐字节寻找帧头，但不把错误字节当成完整帧。
            if buffers[direction][:2] != b"SP":
                del buffers[direction][0]
                integrity[direction]["discarded_bytes"] += 1
                continue
            raw = bytes(buffers[direction][:size])
            if crc16_sp(raw[:-2]) != int.from_bytes(raw[-2:], "little"):
                integrity[direction]["crc_errors"] += 1
                del buffers[direction][0]
                continue
            del buffers[direction][:size]
            values = struct.unpack(layout, raw)
            if any(not math.isfinite(value) for value in values[2:-1] if isinstance(value, float)):
                integrity[direction]["nonfinite_frames"] += 1
                continue
            frames[direction].append({"time_s": chunk["time_ns"] / 1e9,
                                      "mode": values[1], "values": values})
    for direction, buffer in buffers.items():
        integrity[direction]["trailing_bytes"] = len(buffer)
    return frames["pc_to_mcu"], frames["mcu_to_pc"], integrity


def empty_target(frame: dict) -> bool:
    """只有 mode 0 且六个运动字段全零，才是 ROI 的无目标心跳。"""
    return frame["mode"] == 0 and all(value == 0.0 for value in frame["values"][2:8])


def target_at(down: list[dict], times: list[float], time_s: float, max_age_ms: int,
              clamp_pitch: bool, pitch_min_deg: float, pitch_max_deg: float) -> tuple[float, float] | None:
    """使用该时刻最近的一份下行目标；空目标、超时和旧版越界目标不进入比较。"""
    index = bisect.bisect_right(times, time_s) - 1
    if index < 0:
        return None
    frame = down[index]
    if frame["mode"] not in (0, 1, 2) or empty_target(frame) or \
            (time_s - frame["time_s"]) * 1000 > max_age_ms:
        return None
    yaw = math.degrees(frame["values"][2])
    pitch = math.degrees(frame["values"][5])
    if clamp_pitch:
        pitch = min(pitch_max_deg, max(pitch_min_deg, pitch))
    elif not pitch_min_deg <= pitch <= pitch_max_deg:
        return None
    return yaw, pitch


def nearest_circle(target_deg: float, actual_deg: float) -> float:
    """上位机 yaw 在 ±180°，实测可能跨圈；选最靠近实测的等价目标。"""
    return actual_deg + math.remainder(target_deg - actual_deg, 360.0)


def percentile(values: list[float], fraction: float) -> float | None:
    """样本为空时不伪造误差数字；其余使用最近秩分位数。"""
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, math.ceil(fraction * len(ordered)) - 1)]


def correlation(xs: list[float], ys: list[float]) -> float | None:
    """对齐波形前先去平均值，避免固定角度偏差被算作响应延迟。"""
    if len(xs) < 30:
        return None
    mx, my = statistics.mean(xs), statistics.mean(ys)
    xx = sum((x - mx) ** 2 for x in xs)
    yy = sum((y - my) ** 2 for y in ys)
    if xx < len(xs) * 4.0 or yy < len(xs) * 1.0:
        return None  # 目标或实测变化太小，不能可靠地估延迟。
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / math.sqrt(xx * yy)


def summarize(down: list[dict], up: list[dict], dap: list[dict], max_age_ms: int,
              clamp_pitch: bool, pitch_min_deg: float, pitch_max_deg: float) -> dict:
    """只在已回中且获云台许可的 DAP 区间比较目标和上行实测。"""
    if not down or not up:
        return {"down_frames": len(down), "up_frames": len(up), "tracking": "缺少双向帧"}
    # 记录所有非空目标中的越界数量，不能只从被接受的配对样本推断目标质量。
    target_rows = [frame for frame in down if frame["mode"] in (0, 1, 2) and not empty_target(frame)]
    out_of_range = sum(not pitch_min_deg <= math.degrees(frame["values"][5]) <= pitch_max_deg
                       for frame in target_rows)
    down_times = [frame["time_s"] for frame in down]
    dap_times = [row["wall_time"] for row in dap]
    eligible = []
    for frame in up:
        index = bisect.bisect_right(dap_times, frame["time_s"]) - 1
        if index < 0 or frame["time_s"] - dap_times[index] > 0.5:
            continue
        if dap[index].get("startup_complete") != 1 or not dap[index].get("functions", 0) & 2:
            continue
        eligible.append(frame)
    pairs = {"yaw": [], "pitch": []}
    for frame in eligible:
        target = target_at(down, down_times, frame["time_s"], max_age_ms,
                           clamp_pitch, pitch_min_deg, pitch_max_deg)
        if target is None:
            continue
        actual_yaw = math.degrees(frame["values"][6])
        actual_pitch = math.degrees(frame["values"][8])
        pairs["yaw"].append(abs(nearest_circle(target[0], actual_yaw) - actual_yaw))
        pairs["pitch"].append(abs(target[1] - actual_pitch))
    result = {"down_frames": len(down), "up_frames": len(up),
              "down_modes": {str(mode): sum(frame["mode"] == mode for frame in down) for mode in (0, 1, 2)},
              "up_modes": {str(mode): sum(frame["mode"] == mode for frame in up) for mode in (0, 1, 2)},
              "target_frames": len(target_rows),
              "empty_mode0_frames": sum(empty_target(frame) for frame in down),
              "out_of_range_pitch_frames": out_of_range,
              "control_max_age_ms": max_age_ms, "clamp_pitch": clamp_pitch,
              "pitch_range_deg": [pitch_min_deg, pitch_max_deg],
              "metric_scope": "仅 DAP 已回中、云台许可有效且下行目标未过期的区间；DAP 非原子采样",
              "paired_samples": len(pairs["yaw"])}
    for axis in ("yaw", "pitch"):
        result[f"{axis}_abs_error_p50_deg"] = percentile(pairs[axis], 0.5)
        result[f"{axis}_abs_error_p90_deg"] = percentile(pairs[axis], 0.9)
        best = None
        # 上行约 200 Hz；每 20 ms 取一个点，试探实测落后目标 0～500 ms 的相关性。
        for lag_ms in range(0, 501, 20):
            x_values, y_values = [], []
            last_sample = -math.inf
            for frame in eligible:
                if frame["time_s"] - last_sample < 0.02:
                    continue
                target = target_at(down, down_times, frame["time_s"] - lag_ms / 1000,
                                   max_age_ms, clamp_pitch, pitch_min_deg, pitch_max_deg)
                if target is None:
                    continue
                actual = math.degrees(frame["values"][6 if axis == "yaw" else 8])
                goal = nearest_circle(target[0], actual) if axis == "yaw" else target[1]
                x_values.append(goal)
                y_values.append(actual)
                last_sample = frame["time_s"]
            score = correlation(x_values, y_values)
            if score is not None and score >= 0.6 and (best is None or score > best[1]):
                best = (lag_ms, score, len(x_values))
        result[f"{axis}_lag_candidate"] = None if best is None else {
            "ms": best[0], "correlation": round(best[1], 3), "samples": best[2],
            "note": "波形相关性估计，不是电机闭环的精确延迟"}
    return result


def render(down: list[dict], up: list[dict], dap: list[dict], stop_events: list[dict],
           anchor_s: float | None, result: dict, out: Path) -> None:
    """上、下行共用时间轴；红色目标点表示超出本次输入范围的 pitch 角。"""
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError as error:
        raise RuntimeError("画 PNG 需要 Pillow；当前 Windows Python 已安装，WSL Python 尚未安装") from error

    if not down or not up:
        raise ValueError("画图需要双向帧")
    width, height = 1600, 970
    image = Image.new("RGB", (width, height), "#101723")
    draw = ImageDraw.Draw(image)
    try:
        font = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 19)
        small = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 15)
    except OSError:
        font = ImageFont.load_default()
        small = font
    left, right = 95, 1540
    start = min(down[0]["time_s"], up[0]["time_s"])
    end = max(down[-1]["time_s"], up[-1]["time_s"])
    duration = max(1.0, end - start)
    x_of = lambda t: left + (t - start) / duration * (right - left)
    target_rows = [frame for frame in down if frame["mode"] in (0, 1, 2) and not empty_target(frame)]
    yaw_values = [math.degrees(frame["values"][6]) for frame in up]
    up_times = [row["time_s"] for row in up]
    yaw_goals = [nearest_circle(math.degrees(frame["values"][2]), yaw_values[min(
        len(up) - 1, bisect.bisect_left(up_times, frame["time_s"]))])
                 for frame in target_rows]
    pitch_values = [math.degrees(frame["values"][8]) for frame in up]
    pitch_goals = [math.degrees(frame["values"][5]) for frame in target_rows]

    def panel(top: int, bottom: int, values: list[float], title: str,
              fixed_range: tuple[float, float] | None = None):
        low = fixed_range[0] if fixed_range else math.floor((min(values) - 5) / 10) * 10
        high = fixed_range[1] if fixed_range else math.ceil((max(values) + 5) / 10) * 10
        if high == low:
            high += 10
        draw.rectangle((left, top, right, bottom), outline="#536171")
        for fraction in (0.25, 0.5, 0.75):
            y = top + (bottom - top) * fraction
            draw.line((left, y, right, y), fill="#293647")
            draw.text((8, y - 10), f"{high - fraction * (high - low):.0f}", font=small, fill="#b4bfcc")
        draw.text((left + 6, top + 4), title, font=font, fill="#e6ebf1")
        return lambda value: bottom - (value - low) / (high - low) * (bottom - top)

    yaw_y = panel(105, 365, yaw_values + yaw_goals, "yaw：下行目标与上行实测 (°)")
    pitch_y = panel(405, 665, pitch_values + pitch_goals, "pitch：原始角，正值为物理低头 (°)")
    state_y = panel(705, 870, [0, 8], "DAP 功能许可：0=失能，2=云台，6=云台＋发射软件许可", (0, 8))
    draw.text((95, 18), "SP 自瞄跟踪：目标 / 实测 / 许可", font=font, fill="#f2f4f8")
    draw.text((95, 51), "橙点=下行目标；红点=pitch 超本次输入范围；紫点=钳位目标；青线=上行实测；红竖线=停机",
              font=small, fill="#abb8c9")
    draw.text((95, 77), f"跟踪期限 {result['control_max_age_ms']} ms；pitch 钳位 {result['clamp_pitch']}；"
              f"配对样本 {result['paired_samples']}；延迟仅作相关性估计", font=small, fill="#abb8c9")
    for axis, mapper, index in (("yaw", yaw_y, 6), ("pitch", pitch_y, 8)):
        points = [(x_of(frame["time_s"]), mapper(math.degrees(frame["values"][index])))
                  for frame in up[::3]]
        if len(points) > 1:
            draw.line(points, fill="#67d6e7", width=2)
    for frame, yaw in zip(target_rows, yaw_goals):
        x = x_of(frame["time_s"])
        raw_pitch = math.degrees(frame["values"][5])
        for value, mapper, color in ((yaw, yaw_y, "#ffba63"),
                                      (raw_pitch, pitch_y, "#ff5f6b" if not result["pitch_range_deg"][0]
                                       <= raw_pitch <= result["pitch_range_deg"][1] else "#ffba63")):
            y = mapper(value)
            draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill=color)
    if result["clamp_pitch"]:
        for frame in target_rows:
            raw = math.degrees(frame["values"][5])
            clipped = min(result["pitch_range_deg"][1], max(result["pitch_range_deg"][0], raw))
            if clipped != raw:
                x, y = x_of(frame["time_s"]), pitch_y(clipped)
                draw.rectangle((x - 2, y - 2, x + 2, y + 2), fill="#a48df2")
    for row in dap:
        x = x_of(row["wall_time"])
        if left <= x <= right:
            y = state_y(row.get("functions", 0))
            draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill="#8dec96")
    if anchor_s is not None:
        for event in stop_events:
            x = x_of(anchor_s + event["ms"] / 1000)
            if left <= x <= right:
                draw.line((x, 105, x, 870), fill="#ff5f6b", width=2)
                draw.text((x + 4, 108), str(event["reason"]), font=small, fill="#ff8891")
    for second in range(math.ceil(duration) + 1):
        x = x_of(start + second)
        if x <= right:
            draw.line((x, 870, x, 879), fill="#8794a6")
            draw.text((x - 4, 886), str(second), font=small, fill="#c8d0da")
    draw.text((95, 930), "时间从首帧算起；mode 0 全零不画目标。DAP 逐项读取，许可点不是原子采样。",
              font=small, fill="#9faabd")
    out.parent.mkdir(parents=True, exist_ok=True)
    image.save(out)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wire", type=Path, required=True)
    parser.add_argument("--dap", type=Path)
    parser.add_argument("--stops", type=Path)
    parser.add_argument("--anchor", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--summary", type=Path)
    parser.add_argument("--firmware", type=Path, help="本次板上 ELF；仅取 SHA256，不读取或改写 MCU")
    parser.add_argument("--control-max-age-ms", type=int, default=50)
    parser.add_argument("--clamp-pitch", action="store_true")
    parser.add_argument("--pitch-min-deg", type=float, default=-25)
    parser.add_argument("--pitch-max-deg", type=float, default=35)
    args = parser.parse_args()
    if args.control_max_age_ms <= 0 or args.pitch_min_deg >= args.pitch_max_deg:
        parser.error("跟踪期限和 pitch 范围须为正的有效区间")
    down, up, integrity = read_wire(args.wire)
    dap = [json.loads(line) for line in args.dap.read_text(encoding="utf-8").splitlines()] if args.dap else []
    stops = json.loads(args.stops.read_text(encoding="utf-8"))["gimbal_stop_events"] if args.stops else []
    anchor_s = json.loads(args.anchor.read_text(encoding="utf-8"))["anchor_s"] if args.anchor else None
    result = summarize(down, up, dap, args.control_max_age_ms, args.clamp_pitch,
                       args.pitch_min_deg, args.pitch_max_deg)
    result["integrity"] = integrity
    result["wire_sha256"] = hashlib.sha256(args.wire.read_bytes()).hexdigest()
    result["dap_sha256"] = hashlib.sha256(args.dap.read_bytes()).hexdigest() if args.dap else None
    result["firmware_sha256"] = hashlib.sha256(args.firmware.read_bytes()).hexdigest() if args.firmware else None
    render(down, up, dap, stops, anchor_s, result, args.out)
    summary = args.summary or args.out.with_suffix(".json")
    summary.parent.mkdir(parents=True, exist_ok=True)
    summary.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"plot": str(args.out.resolve()), "summary": str(summary.resolve()),
                      "paired_samples": result["paired_samples"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
