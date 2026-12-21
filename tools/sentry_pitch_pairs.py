"""用上位机 TX 文本核对哨兵 pitch 同拍记录。只读文件，不访问端口或生成 SP 帧。

要求两端覆盖同一段完整收发。不尝试找“最像”的平移，不计算跨设备的单程延迟。
"""

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re

if __package__:
    from . import sentry_pitch_capture as capture
else:
    import sentry_pitch_capture as capture


require = capture.require
COLUMNS = ("seq", "tick", "cycle", "rx", "mode", "selected", "legal", "above", "inhibit",
           "request_deg", "decision_deg", "published_deg", "goal_deg", "angle_deg", "rate_dps",
           "torque_ref", "ref_count", "ref_min", "ref_max", "ref_mean", "dm_pos", "dm_vel", "dm_torque", "rx_ms", "imu_ms", "calc_ms", "dm_ms",
           "generation", "stick", "initial", "held", "updated", "paired", "visual_pair")


def read_tx(path, *, tracking_0212=False):
    """只接受实测所见的逐帧日志；校验字用打印的原值，不用舍入后的浮点数重新组包。"""
    raw = path.read_bytes()
    encoding = "utf-16" if raw.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig"
    modes = ("0", "1", "2") if tracking_0212 else ("0", "1")
    previous = None
    for line, text in enumerate(raw.decode(encoding).splitlines(), 1):
        if "[Gimbal][TX]" not in text:
            continue
        where = f"上位机第 {line} 行"
        dt = re.match(r"^\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d{3})\]", text)
        require(dt and text.count("[Gimbal][TX]") == 1, where + "缺时间或混入多帧")
        stamp = datetime.fromisoformat(dt[1])
        require(previous is None or previous <= stamp, where + "时间倒退")
        previous = stamp
        items = re.findall(r"(?:^|\s)(head|mode|pitch|crc16)=([^\s]+)", text.split("[Gimbal][TX]")[1])
        values = dict(items)
        require(len(items) == len(values) == 4 and values["head"] == "SP", where + "字段不全、重复或帧头不符")
        require(values["mode"] in modes, where + "不是这版支持的只跟踪或释放模式")
        require(re.fullmatch(r"0[xX][0-9a-fA-F]{1,4}", values["crc16"]), where + "缺少原始校验字")
        pitch = -math.degrees(float(values["pitch"]))  # 哨兵 IMU 方向与物理抬头相反。
        require(math.isfinite(pitch), where + "角度无效")
        tag = line, dt[1], int(values["mode"]), int(values["crc16"], 16), pitch
        if not tracking_0212:
            yield tag  # 旧日志仍返回五个字段，不能以此导入模式 2。
            continue
        # 模式与 CRC 必须先和板内接收行对上。TX 速度是请求值，不代表滑模实际使用了它。
        derivatives = re.findall(r"(?:^|\s)(pitch_vel|pitch_acc)=([^\s]+)", text.split("[Gimbal][TX]")[1])
        fields = dict(derivatives)
        require(len(derivatives) == len(fields), where + "导数字段重复")
        rate = accel = None
        if tag[2] and "pitch_vel" in fields:
            rate = -math.degrees(float(fields["pitch_vel"]))
            require(math.isfinite(rate), where + "请求角速度无效")
        if tag[2] and "pitch_acc" in fields:
            accel = -math.degrees(float(fields["pitch_acc"]))
            require(math.isfinite(accel), where + "请求角加速度无效")
        yield (*tag, rate, accel)


def match(folder, log, dest):
    """逐项比对新增收帧。CRC 重复时仍按序号前进，缓存重用则不得消耗下一条 TX。"""
    summary = capture.audit(folder)
    tracking = summary["outcome"] == "tracking_0212_complete"
    require(tracking or summary["outcome"] == "passive_complete", "失能测试不能作为视觉跟随数据")
    log_hash = capture.digest(log)
    sent = iter(read_tx(log, tracking_0212=tracking))
    count = 0
    results = []
    first_updates = {}
    previous_rx = summary["first"]["rx"]
    tag = None
    tags = set()
    with (folder / "samples.jsonl").open(encoding="utf8") as src:
        for ln in src:
            entry = json.loads(ln)
            d = entry["d"]
            if d["rx"] != previous_rx:
                require(d["rx"] == previous_rx + 1 and d["cached"], "输入跳号或新帧在首次观察前已被清除")
                tag = next(sent, None)
                require(tag is not None, "有 MCU 收帧但没有对应 TX")
                previous_rx = d["rx"]
                count += 1
                arrival = d["rx_ms"]
                require(-1 <= d["tick"] - arrival <= 25, "新收帧时间与采样不一致")
            tx_line = tx_time = age = rate = accel = None
            if d["cached"]:
                require(tag is not None and arrival == d["rx_ms"], "缓存无对应 TX 或同一帧到达时间改变")
                tx_line, tx_time, mode, crc, up = tag[:5]
                require((mode, crc) == (d["mode"], d["crc16"]), f"第 {tx_line} 行模式或校验字与 MCU 不符")
                tags.add((mode, crc))
                # mode=0 只释放来源。其占位值不是角度，不能补画到 0°。
                if mode:
                    if tracking:
                        rate, accel = tag[5:]
                    require(abs(up - d["request_deg"]) < 0.001, f"第 {tx_line} 行 pitch 符号或数值不符")
                if d["visual_pair"]:
                    age = d["calc_ms"] - arrival
                    require(0 <= age <= 55, "到达、仲裁和控制器时刻不一致")
                    first_updates.setdefault(d["rx"], age)
            results.append(dict(elapsed_ms=entry["elapsed_ms"], tx_line=tx_line, tx_time=tx_time,
                                age_ms=age, **{k: d[k] for k in COLUMNS}))
            if tracking:
                results[-1].update(requested_rate_dps=rate, requested_accel_dps2=accel)
    require(next(sent, None) is None, "上位机还有没有对应收帧的 TX")
    require(count and len(tags) >= 2, "没有足够不同的标签区分重复帧")
    require(capture.digest(log) == log_hash and
            capture.digest(folder / "samples.jsonl") == summary["samples_sha256"], "核对期间输入发生变化")
    report = dict(build_id=summary["build_id"], samples_sha256=summary["samples_sha256"],
                  tx_log_sha256=log_hash, rows=len(results), matched=count, updated_inputs=len(first_updates),
                  first_update_ms=list(first_updates.values()))
    dest.mkdir(parents=True, exist_ok=False)  # 所有帧都已核对才允许导出，不能覆盖已有结果。
    with (dest / "pitch.csv").open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    report["csv_sha256"] = capture.digest(dest / "pitch.csv")
    (dest / "pairs.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    return report


def main():
    """从已封存的上、下位机日志生成数据表。缺帧或禁火未通过时返回非零。"""
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path, help="同拍记录目录")
    p.add_argument("tx_log", type=Path, help="同一次完整逐帧日志")
    p.add_argument("output", type=Path, help="新输出目录")
    args = p.parse_args()
    r = match(args.capture, args.tx_log, args.output)
    print(f"匹配 {r['matched']} 次收帧，{r['updated_inputs']} 次观察到对应的控制器更新。")


if __name__ == "__main__":
    try:
        main()
    except (capture.Stop, OSError, KeyError, IndexError, TypeError, ValueError) as e:
        raise SystemExit(f"不能配对：{e}") from e
