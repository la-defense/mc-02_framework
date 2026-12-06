"""由现场人员运行新版 mode 0 空仓回中位试验；只发送 mode 0，不启动发射机构。

打开串口后先只读上行姿态，确认 READY 和机械下止点角度，再发送有限时长的
目标。退出时关闭串口，不把新版 mode 0 误当作停机帧；现场人员须保持遥控双下
并能立即断电。代理不运行此脚本驱动实物。
"""

import argparse
import json
import math
import struct
import time

from integrated_aim_operator_trial import StatusReader
from protocol_observer_serial import crc16


def mode_zero_target(yaw: float) -> bytes:
    """给定当前 yaw，生成 pitch 为 0 rad 的 29 字节 SP 下行帧。"""
    if not math.isfinite(yaw):
        raise ValueError("yaw 必须是有限数")
    payload = struct.pack("<2sB6f", b"SP", 0, yaw, 0.0, 0.0, 0.0, 0.0, 0.0)
    return payload + struct.pack("<H", crc16(payload))


def run(link, seconds: float, clock=time.monotonic, sleep=time.sleep) -> dict:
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
    until = clock() + seconds
    while clock() < until:
        if link.write(frame) != len(frame):
            raise RuntimeError("mode 0 帧未写完整；现场人员应立即断电")
        sent += 1
        current = reader.poll(link)
        if current is not None:
            latest = current
            last_status_at = clock()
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
            "pitch_change_deg": math.degrees(initial["pitch"] - latest["pitch"])}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="STM32 CDC 串口，例如 COM14")
    parser.add_argument("--seconds", required=True, type=float, help="连续发送时长，2～4 秒")
    parser.add_argument("--empty-bench-confirmed", action="store_true", help="确认空仓、限流、无障碍、遥控双下且可断电")
    parser.add_argument("--mode0-moves-gimbal", action="store_true", help="确认新版 mode 0 会使云台抬升")
    args = parser.parse_args()
    if not args.empty_bench_confirmed or not args.mode0_moves_gimbal or not math.isfinite(args.seconds) or not 2.0 <= args.seconds <= 4.0:
        parser.error("必须确认现场条件和 mode 0 动作，时长限制为 2～4 秒")

    import serial  # 离线测试不需要接入串口硬件。

    # 离开 with 后关闭端口；不发送额外 mode 0，由 50 ms 帧超时撤销自动目标。
    with serial.Serial(args.port, 921600, timeout=0.005, write_timeout=0.05) as link:
        result = run(link, args.seconds)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
