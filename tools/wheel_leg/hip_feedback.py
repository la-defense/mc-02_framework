"""离线检查四髋 CAN 记录。输入为单条总线的原始帧；不打开设备、不发帧、不写零位。"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import statistics
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

if __package__:
    from . import generate_motor_readback as source
else:
    import generate_motor_readback as source


# 这些数只用于筛选静止片段，不是电机的运行限值。
MIN_COUNT = 5
MIN_SPAN_US = 100_000
MAX_SPREAD_RAD = 0.015
MAX_SPEED_RAD_S = 0.10
FIELDS = ("rx_us", "can_id", "kind", "dlc", "data_hex")
DECODED = (*FIELDS, "result", "label", "state", "motor_id", "p_code", "p_rad",
           "v_rad_s", "t_nm", "mos_raw", "coil_raw")


@dataclass(frozen=True)
class Frame:
    """主机接收时刻相对本次采集起点，单位 µs。kind 只接受 std_rx 作为反馈。"""
    rx_us: int
    can_id: int
    kind: str
    dlc: int
    data: bytes

    def row(self):
        return (self.rx_us, hex(self.can_id), self.kind, self.dlc, self.data.hex(" "))


def profiles():
    """沿用原图校验和逐台配置。表中 Master ID 只作为候选，仍要核对帧内编号。"""
    record = source.load_record(source.DEFAULT_INPUT)
    ui = record["shared_ui_readback"]
    limits = tuple(float(ui[key]) for key in ("pmax_rad", "vmax_rad_s", "tmax_nm"))
    result = {}
    for motor in record["hips"]:
        if motor["reported_configured_can_bitrate_bps"] != 1_000_000:
            raise ValueError("四髋配置速率已变化，先复核采集接口。")
        if not 1 <= motor["can_id"] <= 15:
            raise ValueError("当前收集器只接受能用低四位逐台核对的非零编号。")
        result[motor["reported_master_id"]] = (motor["label"], motor["can_id"], limits)
    return result


def decode(frame: Frame, table):
    """返回判定与原值。只有同 ID、同编号、失能状态的标准接收帧才作为候选。"""
    if frame.kind != "std_rx":
        return "not_std_rx", {}
    if frame.dlc != 8 or len(frame.data) != 8:
        return "bad_length", {}
    if frame.can_id not in table:
        return "other_id", {}
    label, motor_id, (pmax, vmax, tmax) = table[frame.can_id]
    d = frame.data
    head = {"label": label, "state": d[0] >> 4, "motor_id": d[0] & 15}
    if head["motor_id"] != motor_id:
        return "id_mismatch", head
    # 参数读写回包也可占用同一 Master ID。遇到重叠字节只记为可疑，不能凭此认定报文来源。
    if head["state"] == 0 and d[1] == 0 and d[2] in (0x33, 0x55, 0xAA):
        return "ambiguous_reply", head
    # 与 dm_protocol.c 同样按 16/12/12 位拆分，协议量程与机械行程无关。
    p = int.from_bytes(d[1:3], "big")  # 高字节在前，保留位置原码，供三姿态表核对。
    v = (d[3] << 4) | (d[4] >> 4)  # 速度使用共享字节的高半字节。
    t = ((d[4] & 15) << 8) | d[5]  # 扭矩使用低半字节。
    head.update(p_code=p, p_rad=p * (2*pmax) / 65535 - pmax,
                v_rad_s=v * (2*vmax) / 4095 - vmax, t_nm=t * (2*tmax) / 4095 - tmax,
                mos_raw=d[6], coil_raw=d[7])
    if head["state"] != 0:
        return "enabled" if head["state"] == 1 else "fault_or_unknown", head
    return "candidate", head


def read_csv(path):
    """只读格式明确的 CSV；不猜 ID 进制、方向或丢失字段。"""
    with Path(path).open("r", encoding="utf-8-sig", newline="") as fp:
        rows = csv.DictReader(fp)
        if tuple(rows.fieldnames or ()) != FIELDS:
            raise ValueError("应有列：" + ",".join(FIELDS))
        for row in rows:
            try:
                if None in row or None in row.values():
                    raise ValueError("字段数量异常")
                raw_id = row["can_id"].strip()
                can_id = int(raw_id, 16 if raw_id.lower().startswith("0x") else 10)
                yield Frame(int(row["rx_us"]), can_id, row["kind"], int(row["dlc"]),
                            bytes.fromhex(row["data_hex"]))
            except ValueError as error:
                raise ValueError(f"第 {rows.line_num} 行无效：{error}") from error


def summarize(samples, end_us, age_us):
    """每台只按自己的候选帧统计；其他节点的新帧不能让它变新。"""
    if not samples:
        return {"count": 0, "last_us": None, "age_us": None, "p_rad": None, "issues": ["missing"]}
    times = [s["rx_us"] for s in samples]
    gaps = [b-a for a, b in zip(times, times[1:])]
    positions = [s["p_rad"] for s in samples]
    spread = max(positions) - min(positions)
    speed = max(abs(s["v_rad_s"]) for s in samples)
    issues = []
    if len(set(times)) < MIN_COUNT or times[-1] - times[0] < MIN_SPAN_US:
        issues.append("too_few_or_too_short")
    if end_us - times[-1] > age_us or max(gaps, default=0) > age_us:
        issues.append("stale_or_gap")
    if spread > MAX_SPREAD_RAD or speed > MAX_SPEED_RAD_S:
        issues.append("not_static_or_wrapped")
    return dict(count=len(samples), distinct_times=len(set(times)),
                first_us=times[0], last_us=times[-1], age_us=end_us-times[-1],
                median_gap_us=statistics.median(gaps) if gaps else None,
                max_gap_us=max(gaps, default=None), spread_rad=spread, peak_speed_rad_s=speed,
                p_rad=statistics.median(positions), issues=issues)


def analyze(frames, end_us, age_us, output=None, stream_issues=()):
    """检查指定时间段。末时刻必须来自采集端，不能拿最后收到的时刻替代。"""
    if not isinstance(end_us, int) or end_us <= 0 or not isinstance(age_us, int) or age_us <= 0:
        raise ValueError("采集时长和过期时间应为正整数微秒。")
    table = profiles()
    samples = {name: [] for name in source.LABELS}
    seen, counts = Counter(), Counter()
    last = -1
    for frame in frames:
        seen[hex(frame.can_id)] += 1
        reason, fields = decode(frame, table)
        if frame.rx_us < 0 or frame.rx_us < last or frame.rx_us > end_us:
            reason = "time_error"
        else:
            last = frame.rx_us
        counts[reason] += 1
        record = dict(zip(FIELDS, frame.row()), result=reason, **fields)
        if output is not None:
            output.writerow(record)
        if reason == "candidate":
            samples[fields["label"]].append(record)

    hips = {key: summarize(rows, end_us, age_us) for key, rows in samples.items()}
    issues = list(stream_issues)
    issues.extend(k for k in counts if k != "candidate" and k not in issues)
    if not seen:
        issues.append("no_frames")
    # 四台的静止记录必须有共同时间段；一次轮询的四帧不是四组静止样本。
    overlap = 0
    if all(samples.values()):
        start = max(h["first_us"] for h in hips.values())
        stop = min(h["last_us"] for h in hips.values())
        overlap = stop - start
        if overlap < MIN_SPAN_US:
            issues.append("no_shared_window")
        else:
            # 中位数可能不对应任何原始帧。另选共同窗口中靠近中点的一帧，三姿态表只能引用实际原码。
            for label, records in samples.items():
                shared = [s for s in records if start <= s["rx_us"] <= stop]
                if not shared:
                    issues.append("no_sample_in_overlap")
                    break
                sample = min(shared, key=lambda s: abs(2*s["rx_us"] - start - stop))
                hips[label]["reference"] = {k: sample[k] for k in ("rx_us", "p_code", "p_rad")}
    usable = not issues and not any(h["issues"] for h in hips.values())
    return dict(duration_us=end_us, max_age_us=age_us, seen_ids=dict(seen), counts=dict(counts),
                hips=hips, shared_span_us=max(0, overlap), stream_issues=issues,
                candidate_static_window=usable, motor_output_authorized=False)


def write_report(raw, out, end_us, age_us, origin, stream_issues=()):
    """写入新建目录内的派生记录，不覆盖旧采集。原始文件摘要随结果保存。"""
    saved = out / "frames.csv"
    if raw.resolve() != saved.resolve():
        # 从外部 CSV 回放时保留逐字节副本，三姿态复核无需再次寻找原路径。
        with saved.open("xb") as copy:
            copy.write(raw.read_bytes())
        raw = saved
    with (out / "decoded.csv").open("x", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=DECODED)
        writer.writeheader()
        result = analyze(read_csv(raw), end_us, age_us, writer, stream_issues)
    result.update(origin=origin, raw_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(),
                  config_sha256=hashlib.sha256(source.DEFAULT_INPUT.read_bytes()).hexdigest())
    with (out / "summary.json").open("x", encoding="utf-8") as fp:
        json.dump(result, fp, indent=2, ensure_ascii=False, allow_nan=False)
        fp.write("\n")
    print("来源", origin, "ID 计数", result["seen_ids"], "异常", result["stream_issues"])
    for label, h in result["hips"].items():
        print(label, "候选", h["count"], "位置中位值(rad)", h["p_rad"],
              "末帧距结束(µs)", h["age_us"], "问题", h["issues"])
    print("仅供静态复核，不能用于驱动。记录目录：", out)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--end-us", type=int, required=True, help="相对采集起点的实际结束时刻")
    parser.add_argument("--max-age-us", type=int, required=True, help="本次筛选允许的最大帧间隔和末帧年龄")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    result = write_report(args.csv, args.out, args.end_us, args.max_age_us, "csv_replay")
    return 0 if result["candidate_static_window"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
