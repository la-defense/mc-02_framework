"""由现场人员运行新版 mode 0 空仓回中位试验；只发送 mode 0，不启动发射机构。

打开串口后先只读上行姿态，确认 READY 和机械下止点角度，再发送有限时长的
目标。退出时关闭串口，不把新版 mode 0 误当作停机帧；现场人员须保持遥控双下
并能立即断电。代理不运行此脚本驱动实物。
"""

import argparse
import csv
import json
import math
import struct
import time
from pathlib import Path

from integrated_aim_operator_trial import StatusReader
from protocol_observer_serial import crc16


def mode_zero_target(yaw: float) -> bytes:
    """给定当前 yaw，生成 pitch 为 0 rad 的 29 字节 SP 下行帧。"""
    if not math.isfinite(yaw):
        raise ValueError("yaw 必须是有限数")
    payload = struct.pack("<2sB6f", b"SP", 0, yaw, 0.0, 0.0, 0.0, 0.0, 0.0)
    return payload + struct.pack("<H", crc16(payload))


def measured_rate_summary(samples: list[tuple[float, float, float]]) -> dict:
    """用约 100 ms 的姿态差估算实际抬升角速度，避开单帧角度抖动。"""
    rates = []
    for index, (now, pitch, _) in enumerate(samples):
        previous = next(((old_time, old_pitch) for old_time, old_pitch, _ in reversed(samples[:index])
                         if 0.08 <= now - old_time <= 0.12), None)
        if previous is None:
            continue
        old_time, old_pitch = previous
        rates.append(math.degrees(old_pitch - pitch) / (now - old_time))
    if not rates:
        return {"rate_window_ms": 100, "measured_peak_dps": None, "measured_p90_dps": None,
                "time_to_5deg_s": None, "time_to_1deg_s": None}
    ascending = sorted(max(0.0, rate) for rate in rates)
    start = samples[0][0]
    to_5deg = next((round(stamp - start, 3) for stamp, pitch, _ in samples
                    if pitch <= math.radians(5)), None)
    to_1deg = next((round(stamp - start, 3) for stamp, pitch, _ in samples
                    if pitch <= math.radians(1)), None)
    return {"rate_window_ms": 100, "measured_peak_dps": round(ascending[-1], 3),
            "measured_p90_dps": round(ascending[min(len(ascending) - 1, math.ceil(len(ascending) * 0.9) - 1)], 3),
            "time_to_5deg_s": to_5deg, "time_to_1deg_s": to_1deg}


def run(link, seconds: float, clock=time.monotonic, sleep=time.sleep,
        trace: list[tuple[float, float, float]] | None = None) -> dict:
    """先只读预检，再以 100 Hz 连续发送 mode 0；失败时关闭端口由调用方负责。"""
    reader = StatusReader()
    latest = None
    last_status_at = clock()
    until = last_status_at + 0.6
    while clock() < until:
        current = reader.poll(link)
        if current is not None:
            latest = current
            last_status_at = clock()
        sleep(0.01)
    if latest is None or latest["mode"] != 1 or clock() - last_status_at > 0.2:
        raise RuntimeError("只读预检未取得新鲜 READY 状态；未发送下行帧")
    if not 0.55 <= latest["pitch"] <= math.radians(40):
        raise RuntimeError("起始 pitch 不在本次机械下止点试验的 0.55 rad～40° 范围；未发送下行帧")

    initial = latest.copy()
    frame = mode_zero_target(initial["yaw"])
    sent = 0
    samples = trace if trace is not None else []
    until = clock() + seconds
    while clock() < until:
        if link.write(frame) != len(frame):
            raise RuntimeError("mode 0 帧未写完整；现场人员应立即断电")
        sent += 1
        current = reader.poll(link)
        if current is not None:
            latest = current
            last_status_at = clock()
            samples.append((last_status_at, current["pitch"], current["pitch_vel"]))
            if current["mode"] != 1:
                raise RuntimeError("READY 已撤销；停止发送")
            if current["pitch"] > initial["pitch"] + math.radians(2):
                raise RuntimeError("pitch 向机械下止点方向偏离超过 2°；停止发送并立即断电")
            if abs(current["yaw"] - initial["yaw"]) > math.radians(5):
                raise RuntimeError("yaw 偏离起点超过 5°；停止发送并立即断电")
        if clock() - last_status_at > 0.2:
            raise RuntimeError("上行状态超过 200 ms 未更新；停止发送")
        sleep(0.01)
    return {"sent_mode": 0, "sent_frames": sent, "initial": initial, "last": latest,
            "status_frames": reader.count, "crc_errors": reader.crc_errors,
            "pitch_change_deg": math.degrees(initial["pitch"] - latest["pitch"]),
            "observed_pitch_samples": len(samples), **measured_rate_summary(samples)}


def save_trace(path: Path, samples: list[tuple[float, float, float]]) -> None:
    """把原始上行 pitch 与报告的角速度保存供离线复核，不把后者当实测变化率。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    start = samples[0][0] if samples else 0.0
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("elapsed_s", "pitch_rad", "pitch_deg", "reported_pitch_vel_rad_s"))
        for stamp, pitch, reported_rate in samples:
            writer.writerow((f"{stamp - start:.6f}", f"{pitch:.9f}",
                             f"{math.degrees(pitch):.6f}", f"{reported_rate:.9f}"))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="STM32 CDC 串口，例如 COM14")
    parser.add_argument("--seconds", required=True, type=float, help="连续发送时长，2～4 秒")
    parser.add_argument("--empty-bench-confirmed", action="store_true", help="确认空仓、限流、无障碍、遥控双下且可断电")
    parser.add_argument("--mode0-moves-gimbal", action="store_true", help="确认新版 mode 0 会使云台抬升")
    parser.add_argument("--trace", type=Path, help="上行姿态 CSV 路径；默认写入 build/MC02-0171-rate/")
    args = parser.parse_args()
    if not args.empty_bench_confirmed or not args.mode0_moves_gimbal or not math.isfinite(args.seconds) or not 2.0 <= args.seconds <= 4.0:
        parser.error("必须确认现场条件和 mode 0 动作，时长限制为 2～4 秒")

    import serial  # 离线测试不需要接入串口硬件。

    # 离开 with 后关闭端口；不发送额外 mode 0，由 50 ms 帧超时撤销自动目标。
    trace = []
    trace_path = args.trace or Path("build/MC02-0171-rate") / f"mode0-{time.strftime('%Y%m%d-%H%M%S')}.csv"
    try:
        with serial.Serial(args.port, 921600, timeout=0, write_timeout=0.05) as link:
            result = run(link, args.seconds, trace=trace)
    finally:
        save_trace(trace_path, trace)
        print(json.dumps({"trace_path": str(trace_path), "observed_pitch_samples": len(trace)}, ensure_ascii=False), flush=True)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
