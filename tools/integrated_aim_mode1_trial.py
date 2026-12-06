"""由现场人员在空仓、限流台架上运行单次 mode 1；摩擦轮接电，拨弹不应转动。

先用 mode 0 回中位，再固定 yaw／pitch 目标短时发送 mode 1。正常结束用 mode 0
撤销发射请求；异常时直接停发，现场人员仍须能立即断电。代理不运行本脚本驱动实物。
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


def target_frame(mode: int, yaw: float) -> bytes:
    """编码 mode 0/1/2；本文件的 run() 仍只发送 mode 0/1。"""
    if mode not in (0, 1, 2) or not math.isfinite(yaw):
        raise ValueError("模式或 yaw 无效")
    payload = struct.pack("<2sB6f", b"SP", mode, yaw, 0.0, 0.0, 0.0, 0.0, 0.0)
    return payload + struct.pack("<H", crc16(payload))


def run(link, seconds: float, clock=time.monotonic, sleep=time.sleep,
        trace: list[tuple[float, str, int, float, float, int, int]] | None = None) -> dict:
    """只读预检后依次执行回中、mode 1 和 mode 0；失去 READY 立即停发。"""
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
        raise RuntimeError("未取得新鲜 READY 状态；未发送控制帧")
    if not 0.55 <= latest["pitch"] <= math.radians(40):
        raise RuntimeError("起始 pitch 不在机械下止点范围；未发送控制帧")

    yaw = latest["yaw"]
    start_pitch = latest["pitch"]
    samples = trace if trace is not None else []
    counts = {"lift": 0, "mode1": 0, "mode0": 0}

    def send(phase: str, mode: int) -> None:
        nonlocal latest, last_status_at
        frame = target_frame(mode, yaw)
        if link.write(frame) != len(frame):
            raise RuntimeError("下行帧未写满；停止发送并由现场人员断电")
        counts[phase] += 1
        current = reader.poll(link)
        if current is not None:
            latest = current
            last_status_at = clock()
            samples.append((last_status_at, phase, mode, current["yaw"],
                            current["pitch"], current["mode"], current["bullet_count"]))
            if current["mode"] != 1:
                raise RuntimeError("READY 已撤销；停止发送")
            if abs(current["yaw"] - yaw) > math.radians(5):
                raise RuntimeError("yaw 偏离起点超过 5°；停止发送并由现场人员断电")
            if phase == "lift":
                if current["pitch"] > start_pitch + math.radians(2):
                    raise RuntimeError("pitch 向机械下止点反向移动；停止发送并由现场人员断电")
            elif abs(current["pitch"]) > math.radians(5):
                raise RuntimeError("回中后 pitch 偏离水平超过 5°；停止发送并由现场人员断电")
            if current["bullet_count"] != 0:
                raise RuntimeError("空仓试验出现弹丸计数；停止发送并由现场人员断电")
        if clock() - last_status_at > 0.2:
            raise RuntimeError("上行状态超过 200 ms 未更新；停止发送")

    lift_start = clock()
    while True:
        if clock() - lift_start > 3.5:
            raise RuntimeError("3.5 秒内 pitch 未到水平附近；停止发送")
        send("lift", 0)
        if latest["pitch"] <= math.radians(1):
            break
        sleep(0.01)

    active_start = clock()
    while clock() - active_start < seconds:
        send("mode1", 1)
        sleep(0.01)
    # 只在正常完成后再发 mode 0；异常分支不继续发新控制帧。
    stop_start = clock()
    while clock() - stop_start < 1.0:
        send("mode0", 0)
        sleep(0.01)
    return {"sent_mode": 1, "sent_frames": counts, "status_frames": reader.count,
            "crc_errors": reader.crc_errors, "trace_samples": len(samples),
            "initial_yaw_rad": yaw, "last": latest}


def save_trace(path: Path, samples: list[tuple[float, str, int, float, float, int, int]]) -> None:
    """异常退出也保存已回传的姿态和阶段，便于与 DAP 记录对照。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    start = samples[0][0] if samples else 0.0
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("elapsed_s", "phase", "sent_mode", "yaw_rad", "pitch_rad",
                         "status_mode", "bullet_count"))
        for stamp, phase, mode, yaw, pitch, status_mode, bullet_count in samples:
            writer.writerow((f"{stamp-start:.6f}", phase, mode, f"{yaw:.9f}",
                             f"{pitch:.9f}", status_mode, bullet_count))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="当前 STM32 CDC 串口，例如 COM14")
    parser.add_argument("--seconds", type=float, default=3.0, help="mode 1 时长，2～4 秒，默认 3 秒")
    parser.add_argument("--empty-bench-confirmed", action="store_true", help="确认空仓、限流、底盘断电、双轴无障碍且可立即断电")
    parser.add_argument("--shooter-powered-confirmed", action="store_true", help="确认两摩擦轮接电，拨弹电机虽接电但本次不应动作")
    parser.add_argument("--trace", type=Path, help="CSV 路径；默认写入 build/MC02-0171-mode12/")
    args = parser.parse_args()
    if not args.empty_bench_confirmed or not args.shooter_powered_confirmed or not math.isfinite(args.seconds) or not 2 <= args.seconds <= 4:
        parser.error("必须确认现场条件，并把 mode 1 时长设为 2～4 秒")
    import serial  # 离线测试不接入串口硬件。
    trace = []
    path = args.trace or Path("build/MC02-0171-mode12") / f"mode1-{time.strftime('%Y%m%d-%H%M%S')}.csv"
    try:
        with serial.Serial(args.port, 921600, timeout=0, write_timeout=0.05) as link:
            result = run(link, args.seconds, trace=trace)
    finally:
        save_trace(path, trace)
        print(json.dumps({"trace_path": str(path), "trace_samples": len(trace)}, ensure_ascii=False), flush=True)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
