"""达妙旧款 USB2CAN 串口版的四髋接收器。只读 921600 8N1；不配置 CAN，不发查询或控制。

需要 pyserial。只用于已独立确认型号和速率的经典 CAN 转串口设备。
不能用它打开 USB2CANFD、调试器 CDC 或电机 UART 端口。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

if __package__:
    from . import hip_feedback as feedback
else:
    import hip_feedback as feedback


class SerialFrames:
    """保留半包，直到收到末尾。坏包后逐字节重找包头，不从残包推测电机位置。"""
    def __init__(self):
        self.pending = bytearray()
        self.errors = Counter()

    def feed(self, chunk, rx_us):
        self.pending.extend(chunk)
        frames = []
        while len(self.pending) >= 16:
            if self.pending[0] != 0xAA or self.pending[15] != 0x55:
                self.errors["desync_bytes"] += 1
                del self.pending[0]
                continue
            packet = self.pending[:16]
            del self.pending[:16]
            if packet[1] != 0x11:
                self.errors[f"not_rx_{packet[1]:02x}"] += 1
                continue
            # 第 2 字节低六位是长度，高位标识扩展帧和远程帧；只将 0x08 当标准八字节数据。
            size = packet[2] & 0x3F  # 非八字节的数据仍留档，但不能送入位置解码。
            kind = "std_rx" if packet[2] < 0x40 else "flagged_rx"  # 不靠未实测的标志位区分扩展、远程。
            can_id = int.from_bytes(packet[3:7], "little")  # 转换器用小端 ID；电机位置另按大端读。
            frames.append(feedback.Frame(rx_us, can_id, kind, size, bytes(packet[7:15][:size])))
        return frames

    def finish(self):
        errors = dict(self.errors)
        if self.pending:
            errors["tail_bytes"] = len(self.pending)
        return errors


def require_adapter(ports, port, serial_number):
    """对照现场枚举的端口、VID/PID 和序列号，不猜端口，不打开其他设备。"""
    matches = [d for d in ports if d.device.casefold() == port.casefold()]
    if len(matches) != 1 or not serial_number:
        raise ValueError("未找到指定的唯一适配器。")
    d = matches[0]
    if (d.vid, d.pid, d.serial_number) != (0x2E88, 0x4603, serial_number):
        raise ValueError("设备与本车确认的串口适配器不符；拒绝打开。")
    return d.device


def collect(read_chunk, out, seconds, age_us, port, clock=time.monotonic_ns, *, origin="synthetic_replay"):
    """只接收读取函数。为每批原始字节保存主机时间，不把 USB 到达间隔当硬件时间戳。"""
    table = feedback.profiles()
    parser = SerialFrames()
    raw = out / "frames.csv"
    total = 0
    reason = None
    utc = datetime.now(timezone.utc).isoformat()
    start = clock()
    stop = start + int(seconds * 1_000_000_000)
    print("开始记录，数据来源：", origin, utc, flush=True)
    with (out / "serial.bin").open("xb") as dump, (out / "chunks.csv").open(
            "x", encoding="utf-8", newline="") as chunks, raw.open("x", encoding="utf-8", newline="") as fp:
        boundaries = csv.writer(chunks)
        boundaries.writerow(("rx_us", "start_byte", "size"))
        writer = csv.writer(fp)
        writer.writerow(feedback.FIELDS)
        try:
            while clock() < stop and reason is None:
                buf = read_chunk()
                if not buf:
                    continue
                now = (clock() - start) // 1000
                dump.write(buf)
                boundaries.writerow((now, total, len(buf)))
                total += len(buf)
                for frame in parser.feed(buf, now):
                    writer.writerow(frame.row())
                    result, fields = feedback.decode(frame, table)
                    # 只停止记录并提示。不能以“停止采集”代替现场切断动力。
                    if reason is None and result in ("enabled", "fault_or_unknown"):
                        reason = result
                        print("停止采集：状态异常，请现场切断动力。", fields, flush=True)
        except (OSError, KeyboardInterrupt) as exc:
            reason = type(exc).__name__
            print("接收中断，已保留中断前的字节。", reason, flush=True)
    end_us = max(1, (clock() - start) // 1000)
    issues = parser.finish()
    if reason:
        issues[reason] = 1
    meta = dict(origin=origin, start_utc=utc, clock="host monotonic, last byte of USB read batch",
                adapter_port=port, serial_settings="921600 8N1", can_bitrate_measured=None,
                application_tx_frames=0, serial_octets_received=total, stop_reason=reason,
                parser_issues=issues, elapsed_us=end_us,
                chunks_sha256=hashlib.sha256((out / "chunks.csv").read_bytes()).hexdigest(),
                serial_sha256=hashlib.sha256((out / "serial.bin").read_bytes()).hexdigest())
    with (out / "capture.json").open("x", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)
        f.write("\n")
    print("结束：接收字节", total, "应用发帧 0；不代表适配器电气静默。")
    return feedback.write_report(raw, out, end_us, age_us, origin, issues)


def verify_capture(folder, summary):
    """用原串口字节、分批时刻重建每帧，与 CSV 逐帧核对。只验证文件一致性，不认证设备身份。"""
    capture = json.loads((folder / "capture.json").read_text(encoding="utf-8"))
    dump = (folder / "serial.bin").read_bytes()
    chunks = folder / "chunks.csv"
    if (capture["origin"] != summary["origin"] or capture["elapsed_us"] != summary["duration_us"] or
            capture["serial_sha256"] != hashlib.sha256(dump).hexdigest() or
            capture["chunks_sha256"] != hashlib.sha256(chunks.read_bytes()).hexdigest() or
            capture["serial_octets_received"] != len(dump) or capture["application_tx_frames"] != 0 or
            capture["stop_reason"] is not None):
        raise ValueError("capture_mismatch")
    parser = SerialFrames()
    recorded = feedback.read_csv(folder / "frames.csv")
    cursor = last = 0
    with chunks.open(encoding="utf-8", newline="") as f:
        batches = csv.reader(f)
        if next(batches, None) != ["rx_us", "start_byte", "size"]:
            raise ValueError("capture_mismatch")
        for row in batches:
            t, start, n = map(int, row)
            if start != cursor or n < 1 or not last <= t <= capture["elapsed_us"]:
                raise ValueError("capture_mismatch")
            cursor = start + n  # 必须顺序覆盖原始数据，既不跳过也不重复引用。
            last = t
            for frame in parser.feed(dump[start:cursor], t):
                if next(recorded, None) != frame:
                    raise ValueError("capture_mismatch")
    issues = parser.finish()  # 先看重放是否复现了原有的残包和错包，再判断这段数据能否用来标定。
    if cursor != len(dump) or issues != capture["parser_issues"] or next(recorded, None) is not None:
        raise ValueError("capture_mismatch")
    if issues:
        # 例如原件和回放都只收到 4 个零散字节，不能据此误报归档被改动。
        detail = ",".join(f"{name}={count}" for name, count in sorted(issues.items()))
        raise ValueError("serial_stream:" + detail)
    if not dump:
        raise ValueError("no_serial_bytes")  # 空串口记录与有字节但无合格静止窗口要分开排查。


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--serial-number", required=True, help="USB 实例序列号；必须与现场设备相同")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=int, default=10, choices=range(1, 61), metavar="1..60")
    parser.add_argument("--max-age-us", type=int, required=True, help="仅用于离线筛选片段")
    parser.add_argument("--adapter-confirmed", action="store_true", help="已确认是达妙经典 USB2CAN 串口版")
    args = parser.parse_args()
    if not args.adapter_confirmed or args.max_age_us <= 0:
        parser.error("须核对适配器，并提供正的最大帧间隔。")

    import serial
    from serial.tools.list_ports import comports

    name = require_adapter(comports(), args.port, args.serial_number)
    feedback.profiles()
    args.out.mkdir(parents=True, exist_ok=False)
    # 创建对象时不打开端口，先关闭流控和 DTR/RTS。没有任何串口写入路径。
    port = serial.Serial(port=None, baudrate=921600, timeout=0.02, rtscts=False, dsrdtr=False)
    port.dtr = port.rts = False
    port.port = name
    port.open()
    try:
        def read_chunk():
            return port.read(min(4096, max(1, port.in_waiting)))

        result = collect(read_chunk, args.out, args.seconds, args.max_age_us, name,
                         origin="dm_usb2can_serial_rx")
    finally:
        port.close()
    return 0 if result["candidate_static_window"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
