#!/usr/bin/env python3
"""旧版固件的空仓自瞄短时试验；新版 mode 0 会使云台抬升，本入口已停用。

只接受显式串口、模式和现场确认。先以 mode 0 等待 READY，再把当前回传角度
作为目标发送 mode 1/2；退出时重复发送 mode 0。串口断开时仍须现场断电。
"""

import argparse
import json
import math
import struct
import time

from protocol_observer_serial import crc16


def command_frame(mode: int, yaw: float, pitch: float) -> bytes:
    """生成 SP 下行帧；目标角度使用回传的 rad，前馈速度和加速度为零。"""
    if mode not in (0, 1, 2) or not math.isfinite(yaw) or not math.isfinite(pitch):
        raise ValueError("模式或角度无效")
    if mode == 0:
        yaw = pitch = 0.0
    payload = struct.pack("<2sB6f", b"SP", mode, yaw, 0.0, 0.0, pitch, 0.0, 0.0)
    return payload + struct.pack("<H", crc16(payload))


def status_frame(frame: bytes) -> dict:
    """检查 43 字节上行状态；上行 mode 是 READY 状态，不是下行回显。"""
    if len(frame) != 43 or frame[:2] != b"SP" or crc16(frame[:41]) != struct.unpack_from("<H", frame, 41)[0]:
        raise ValueError("上行帧头、长度或 CRC 不符")
    fields = struct.unpack("<2sB9fHH", frame)
    if not all(math.isfinite(value) for value in fields[2:11]):
        raise ValueError("上行姿态含非有限数值")
    return {"mode": fields[1], "yaw": fields[6], "pitch": fields[8],
            "pitch_vel": fields[9], "bullet_count": fields[11]}


class StatusReader:
    """从 USB 字节流中逐帧寻找状态，坏帧不会被当作有效姿态。"""

    def __init__(self):
        self.buffer = bytearray()
        self.count = 0
        self.crc_errors = 0

    def poll(self, link):
        self.buffer.extend(link.read(512))
        newest = None
        while len(self.buffer) >= 43:
            if self.buffer[:2] != b"SP":
                del self.buffer[0]
                continue
            try:
                newest = status_frame(bytes(self.buffer[:43]))
            except ValueError:
                self.crc_errors += 1
                del self.buffer[0]
                continue
            self.count += 1
            del self.buffer[:43]
        if len(self.buffer) > 4096:
            raise RuntimeError("上行缓冲超过 4096 字节")
        return newest


def stop_with_mode_zero(link):
    """正常退出和异常退出都发多份停机帧；失败时由现场人员直接断电。"""
    frame = command_frame(0, 0.0, 0.0)
    for _ in range(30):
        if link.write(frame) != len(frame):
            raise RuntimeError("mode 0 帧未写完整")
        time.sleep(0.01)


def legacy_main():
    """保留旧版试验实现供离线追溯；不得用于新版固件。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="当前 STM32 CDC 串口，例如 COM14")
    parser.add_argument("--mode", required=True, type=int, choices=(0, 1, 2), help="0=只读预检；1=云台与摩擦轮；2=再加空仓拨弹")
    parser.add_argument("--seconds", required=True, type=float, help="发模式帧时长，0.5～5 秒")
    parser.add_argument("--empty-bench-confirmed", action="store_true", help="现场人员确认空仓、限流、无障碍且可断电")
    args = parser.parse_args()
    if not args.empty_bench_confirmed or not math.isfinite(args.seconds) or not 0.5 <= args.seconds <= 5.0:
        parser.error("须由现场人员确认空仓台架，并把时长限制在 0.5～5 秒")

    import serial  # 离线单元测试不需要串口设备。

    reader = StatusReader()
    latest = None
    last_status = 0.0
    sent = 0
    max_yaw_change = max_pitch_change = 0.0
    with serial.Serial(args.port, 921600, timeout=0.005, write_timeout=0.05) as link:
        try:
            # 主机打开 DTR 后，mode 0 帧让 MCU 建立 READY，同时保持执行器失能。
            until = time.monotonic() + 0.5
            while time.monotonic() < until:
                link.write(command_frame(0, 0.0, 0.0))
                current = reader.poll(link)
                if current is not None:
                    latest = current
                    last_status = time.monotonic()
                time.sleep(0.01)
            if latest is None or latest["mode"] != 1 or time.monotonic() - last_status > 0.2:
                raise RuntimeError("未读到 READY 状态，未发送 mode 1/2")
            initial = latest.copy()
            print(json.dumps({"preflight_status": initial, "status_frames": reader.count,
                              "crc_errors": reader.crc_errors}, ensure_ascii=False), flush=True)
            if args.mode == 0:
                return  # 只读预检只发 mode 0；finally 仍会重复发停机帧。
            if abs(initial["pitch"]) > math.radians(25):
                raise RuntimeError("当前 pitch 超出保守的 ±25° 台架范围，未发送 mode 1/2")
            active = command_frame(args.mode, initial["yaw"], initial["pitch"])
            until = time.monotonic() + args.seconds
            while time.monotonic() < until:
                if link.write(active) != len(active):
                    raise RuntimeError("下行帧未写完整")
                sent += 1
                current = reader.poll(link)
                if current is not None:
                    latest = current
                    last_status = time.monotonic()
                    if current["mode"] != 1:
                        raise RuntimeError("READY 已撤销")
                    max_yaw_change = max(max_yaw_change, abs(current["yaw"] - initial["yaw"]))
                    max_pitch_change = max(max_pitch_change, abs(current["pitch"] - initial["pitch"]))
                    if max_yaw_change > math.radians(3) or max_pitch_change > math.radians(3):
                        raise RuntimeError("姿态偏离初始角超过 3°")
                if time.monotonic() - last_status > 0.2:
                    raise RuntimeError("上行状态超过 200 ms 未更新")
                time.sleep(0.01)
        except Exception:
            print(json.dumps({"sent_mode": args.mode, "sent_frames": sent, "last_status": latest,
                              "status_frames": reader.count, "crc_errors": reader.crc_errors},
                             ensure_ascii=False), flush=True)
            raise
        finally:
            try:
                stop_with_mode_zero(link)
            except Exception as exc:
                print(f"mode 0 发送失败，现场立即断电：{exc}", flush=True)
                raise
    print(json.dumps({"sent_mode": args.mode, "sent_frames": sent, "status_frames": reader.count,
                      "status_crc_errors": reader.crc_errors, "initial": initial, "last": latest,
                      "max_yaw_change_deg": math.degrees(max_yaw_change),
                      "max_pitch_change_deg": math.degrees(max_pitch_change)}, ensure_ascii=False))


def main():
    """新版 mode 0 会使能云台，拒绝旧脚本的预检和异常停机步骤。"""
    raise SystemExit("旧版 mode 0 停机试验入口已停用；新协议需重新制定现场动作流程")


if __name__ == "__main__":
    main()
