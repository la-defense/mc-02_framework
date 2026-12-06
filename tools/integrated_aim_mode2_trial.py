"""现场人员在空仓台架上运行一次 mode 2；摩擦轮先升速，拨弹仅在固件确认双轮就绪后送料。

先 mode 0 回中，再 mode 1 升速，短时 mode 2；退回 mode 1 停拨弹，最后 mode 0
停摩擦轮。任何异常立即停发，现场人员须能直接断电。代理不运行本脚本驱动实物。
"""

import argparse
import json
import math
import time
from pathlib import Path

from integrated_aim_mode1_trial import StatusReader, save_trace, target_frame


SPINUP_S = 5.0
FEED_S = 0.8
LOADER_STOP_S = 0.3
WHEELS_STOP_S = 1.0


def run(link, clock=time.monotonic, sleep=time.sleep,
        trace: list[tuple[float, str, int, float, float, int, int]] | None = None) -> dict:
    """只读预检后按 0→1→2→1→0 发送；上行失效或越界立即停发。"""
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
    counts = {"lift": 0, "spinup": 0, "feed": 0, "loader_stop": 0, "wheels_stop": 0}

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

    # 五秒 mode 1 只请求摩擦轮；固件仍独立要求双轮速度误差≤5%连续100 ms。
    for phase, mode, duration in (("spinup", 1, SPINUP_S), ("feed", 2, FEED_S),
                                  ("loader_stop", 1, LOADER_STOP_S), ("wheels_stop", 0, WHEELS_STOP_S)):
        started = clock()
        while clock() - started < duration:
            send(phase, mode)
            sleep(0.01)
    return {"sent_modes": counts, "status_frames": reader.count, "crc_errors": reader.crc_errors,
            "trace_samples": len(samples), "initial_yaw_rad": yaw, "last": latest}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="当前 STM32 CDC 串口，例如 COM14")
    parser.add_argument("--empty-bench-confirmed", action="store_true", help="确认空仓、限流、底盘断电、云台无障碍且可立即断电")
    parser.add_argument("--mode1-validated", action="store_true", help="确认 mode 1 已试过：摩擦轮正常、拨弹未动且已停稳")
    parser.add_argument("--loader-powered-confirmed", action="store_true", help="确认拨弹机构接电且已清空弹丸")
    parser.add_argument("--trace", type=Path, help="CSV 路径；默认写入 build/MC02-0171-mode12/")
    args = parser.parse_args()
    if not args.empty_bench_confirmed or not args.mode1_validated or not args.loader_powered_confirmed:
        parser.error("必须确认空仓现场条件、mode 1 结果与拨弹供电")
    import serial  # 离线测试不接入串口硬件。
    trace = []
    path = args.trace or Path("build/MC02-0171-mode12") / f"mode2-{time.strftime('%Y%m%d-%H%M%S')}.csv"
    try:
        with serial.Serial(args.port, 921600, timeout=0, write_timeout=0.05) as link:
            result = run(link, trace=trace)
    finally:
        save_trace(path, trace)
        print(json.dumps({"trace_path": str(path), "trace_samples": len(trace)}, ensure_ascii=False), flush=True)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
