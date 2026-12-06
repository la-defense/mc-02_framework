"""由现场人员运行 mode 0 小圆轨迹；先回水平位，再让 yaw／物理 pitch 各偏转不超过 5°。

只接收当前 COM 口姿态并发送禁火的 mode 0。异常时停发并关闭串口；现场仍须空仓、
限流、云台两轴无障碍、底盘断电且有人可立即断电。代理不运行此脚本驱动实物。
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


RADIUS_RAD = math.radians(5)
ENTRY_S = 1.0
CIRCLE_S = 4.0
RETURN_S = 1.0


def mode_zero_frame(yaw: float, pitch: float) -> bytes:
    """编码 29 字节 SP 帧；角度用 IMU 弧度，速度与加速度均为零。"""
    if not math.isfinite(yaw) or not math.isfinite(pitch):
        raise ValueError("yaw/pitch 必须是有限数")
    payload = struct.pack("<2sB6f", b"SP", 0, yaw, 0.0, 0.0, pitch, 0.0, 0.0)
    return payload + struct.pack("<H", crc16(payload))


def circle_target(yaw_center: float, elapsed: float) -> tuple[str, float, float]:
    """从水平位进入圆周，按正相位画一圈，再回到起始 yaw 和水平 pitch。"""
    if elapsed < ENTRY_S:
        fraction = max(0.0, elapsed / ENTRY_S)
        offset = RADIUS_RAD * (1 - math.cos(math.pi * fraction)) / 2
        return "entry", yaw_center + offset, 0.0
    if elapsed < ENTRY_S + CIRCLE_S:
        phase = 2 * math.pi * (elapsed - ENTRY_S) / CIRCLE_S
        # pitch_sign=-1：物理抬头为正时，SP 回报和下行目标的 pitch 为负。
        return "circle", yaw_center + RADIUS_RAD * math.cos(phase), -RADIUS_RAD * math.sin(phase)
    fraction = min(1.0, (elapsed - ENTRY_S - CIRCLE_S) / RETURN_S)
    offset = RADIUS_RAD * (1 + math.cos(math.pi * fraction)) / 2
    return "return", yaw_center + offset, 0.0


def run(link, clock=time.monotonic, sleep=time.sleep,
        trace: list[tuple[float, str, float, float, float, float, int]] | None = None) -> dict:
    """先只读预检，再仅发 mode 0；上行失效或越界立即停发。"""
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
        raise RuntimeError("起始 pitch 不在机械下止点试验范围；未发送控制帧")

    yaw_center = latest["yaw"]
    initial_pitch = latest["pitch"]
    samples = trace if trace is not None else []
    sent = 0
    # 第一段持续送水平目标，等实际 pitch 到达物理 −1° 附近才移动 yaw。
    lift_start = clock()
    while True:
        now = clock()
        if now - lift_start > 3.5:
            raise RuntimeError("3.5 秒内 pitch 未到水平附近；停止发送")
        target_yaw, target_pitch, phase = yaw_center, 0.0, "lift"
        if link.write(mode_zero_frame(target_yaw, target_pitch)) != 29:
            raise RuntimeError("mode 0 未写满；停止发送并由现场人员断电")
        sent += 1
        current = reader.poll(link)
        if current is not None:
            latest = current
            last_status_at = clock()
            samples.append((last_status_at, phase, target_yaw, target_pitch,
                            current["yaw"], current["pitch"], current["mode"]))
            if current["mode"] != 1:
                raise RuntimeError("READY 已撤销；停止发送")
            if current["pitch"] > initial_pitch + math.radians(2) or abs(current["yaw"] - yaw_center) > math.radians(5):
                raise RuntimeError("回中位阶段姿态偏离；停止发送并由现场人员断电")
            if current["pitch"] <= math.radians(1):
                break
        if clock() - last_status_at > 0.2:
            raise RuntimeError("上行状态超过 200 ms 未更新；停止发送")
        sleep(0.01)

    # 圆心在起始 yaw、物理 pitch 0°；角度各为 ±5°，先平滑到圆周起点。
    motion_start = clock()
    while clock() - motion_start < ENTRY_S + CIRCLE_S + RETURN_S:
        now = clock()
        phase, target_yaw, target_pitch = circle_target(yaw_center, now - motion_start)
        if link.write(mode_zero_frame(target_yaw, target_pitch)) != 29:
            raise RuntimeError("mode 0 未写满；停止发送并由现场人员断电")
        sent += 1
        current = reader.poll(link)
        if current is not None:
            latest = current
            last_status_at = clock()
            samples.append((last_status_at, phase, target_yaw, target_pitch,
                            current["yaw"], current["pitch"], current["mode"]))
            if current["mode"] != 1:
                raise RuntimeError("READY 已撤销；停止发送")
            if abs(current["yaw"] - yaw_center) > math.radians(12) or abs(current["pitch"]) > math.radians(10):
                raise RuntimeError("双轴姿态超过试验范围；停止发送并由现场人员断电")
        if clock() - last_status_at > 0.2:
            raise RuntimeError("上行状态超过 200 ms 未更新；停止发送")
        sleep(0.01)
    circle = [row for row in samples if row[1] == "circle"]
    yaw_span = math.degrees(max(row[4] for row in circle) - min(row[4] for row in circle)) if circle else None
    pitch_span = math.degrees(max(row[5] for row in circle) - min(row[5] for row in circle)) if circle else None
    return {"sent_mode": 0, "sent_frames": sent, "status_frames": reader.count,
            "crc_errors": reader.crc_errors, "trace_samples": len(samples),
            "initial_yaw_rad": yaw_center, "circle_yaw_span_deg": yaw_span,
            "circle_pitch_span_deg": pitch_span, "last": latest}


def save_trace(path: Path, samples: list[tuple[float, str, float, float, float, float, int]]) -> None:
    """保存目标、实测及 READY，异常退出时也保留已收到的数据。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    start = samples[0][0] if samples else 0.0
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("elapsed_s", "phase", "target_yaw_rad", "target_pitch_rad",
                         "yaw_rad", "pitch_rad", "status_mode"))
        for stamp, phase, target_yaw, target_pitch, yaw, pitch, mode in samples:
            writer.writerow((f"{stamp-start:.6f}", phase, f"{target_yaw:.9f}",
                             f"{target_pitch:.9f}", f"{yaw:.9f}", f"{pitch:.9f}", mode))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="当前 STM32 CDC 串口，例如 COM14")
    parser.add_argument("--empty-bench-confirmed", action="store_true", help="确认空仓、限流、底盘断电、双轴无障碍且可断电")
    parser.add_argument("--mode0-moves-gimbal", action="store_true", help="确认此固件 mode 0 仅使能云台")
    parser.add_argument("--trace", type=Path, help="CSV 路径；默认写入 build/MC02-0171-circle/")
    args = parser.parse_args()
    if not args.empty_bench_confirmed or not args.mode0_moves_gimbal:
        parser.error("必须确认现场条件与 mode 0 的作用")
    import serial  # 离线测试不接入串口硬件。
    trace = []
    path = args.trace or Path("build/MC02-0171-circle") / f"circle-{time.strftime('%Y%m%d-%H%M%S')}.csv"
    try:
        with serial.Serial(args.port, 921600, timeout=0, write_timeout=0.05) as link:
            result = run(link, trace=trace)
    finally:
        save_trace(path, trace)
        print(json.dumps({"trace_path": str(path), "trace_samples": len(trace)}, ensure_ascii=False), flush=True)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
