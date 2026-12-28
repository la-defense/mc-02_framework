"""离线核对视觉联动统计。只读 ELF 和四份已保存的文件，不连接探针、启动服务或授予动作许可。"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

if __package__:
    from . import sentry_pitch_capture as pitch
else:
    import sentry_pitch_capture as pitch


MAGIC, VERSION, SIZE, COUNT, PERIOD = 0x314D5653, 1, 1344, 16, 500
HEADER = struct.Struct("<16I")
WINDOW = struct.Struct("<2I8H14f")
MASK = 0xFFFFFFFF
REASON = {1: "release", 2: "lost", 3: "invalid", 4: "gap"}
NAMES = ("start_ms last_ms count max_gap_ms big_sat mini_sat pitch_sat split_imu yaw_motion pitch_motion "
         "yaw_sum2 pitch_sum2 yaw_peak pitch_peak mini_peak yaw_low yaw_high pitch_low pitch_high "
         "wheel_v2 wheel_wz2 big_sum2 mini_sum2 torque_sum2").split()


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def layout(elf):
    """复用现有工具的文件校验。这里不调用 installed()，也没有实时读取入口。"""
    info = pitch.layout(elf)
    symbol = pitch.live._read_elf_symbol
    address, size, data = symbol(str(elf), "sentry_motion_log")
    left = symbol(str(elf), "__imu_trace_start__")[0]
    right = symbol(str(elf), "__imu_trace_end__")[0]
    require(not data and size == SIZE and address % 32 == 0 and left <= address < address + size <= right,
            "统计区不在本 ELF 的观测段内")
    ring = info["ring"]
    require(address + size <= ring or address >= ring + 32 + pitch.SIZE * pitch.COUNT, "统计区与原有记录环重叠")
    require(pitch.digest(elf) == info["sha256"], "检查期间 ELF 已变化")
    return dict(info, motion=address, motion_bytes=size)


def checksum(data):
    """与固件一样跳过最后发布的 magic 和校验字段本身。"""
    value = 2166136261
    for byte in data[4:60] + data[64:]:
        value = ((value ^ byte) * 16777619) & MASK
    return value


def metrics(rows):
    """半秒窗可能缺少开头或结尾，不能把每窗 RMS 相加取平均。"""
    def total(key):
        return sum(row[key] for row in rows)

    def largest(key):
        return max(row[key] for row in rows)

    n = total("count")

    def rms(key):
        return math.sqrt(total(key) / n)

    result = dict(yaw_rms_deg=rms("yaw_sum2"), pitch_rms_deg=rms("pitch_sum2"),
                  yaw_peak_deg=largest("yaw_peak"), pitch_peak_deg=largest("pitch_peak"),
                  mini_peak_deg=largest("mini_peak"), wheel_v_rms_m_s=rms("wheel_v2"),
                  wheel_wz_rms_rad_s=rms("wheel_wz2"), big_rms_raw=rms("big_sum2"),
                  mini_rms_raw=rms("mini_sum2"), pitch_rms_ref=rms("torque_sum2"),
                  split_imu=total("split_imu"), max_gap_ms=largest("max_gap_ms"))
    for axis in ("big", "mini", "pitch"):
        result[axis + "_sat_pct"] = 100 * total(axis + "_sat") / n
    for axis in ("yaw", "pitch"):
        result[axis + "_goal_span_deg"] = largest(axis + "_high") - min(row[axis + "_low"] for row in rows)
        result[axis + "_trajectory_pct"] = 100 * total(axis + "_motion") / n
    return result


def decode(data):
    """按累计窗号还原时间顺序。所有时间差先做 32 位回绕，再判断是否连续。"""
    require(len(data) == SIZE, "统计区长度错误")
    header = HEADER.unpack_from(data)
    require(header[:5] == (MAGIC, VERSION, SIZE, COUNT, PERIOD), "记录未冻结或版本不符")
    session, generation, start, stop, windows, samples, reason, alarms, flags, wire, saved = header[5:]
    require(checksum(data) == saved, "统计区校验失败")
    require(reason in REASON and session and 0 < windows <= MASK // PERIOD + 1, "段头或结束原因异常")
    rows = []
    first_index = max(0, windows - COUNT)
    for i in range(first_index, windows):
        values = WINDOW.unpack_from(data, HEADER.size + (i % COUNT) * WINDOW.size)
        row = dict(zip(NAMES, values))
        n = row["count"]
        first, last = ((tick - start) & MASK for tick in values[:2])
        require(0 < n <= PERIOD, "窗口拍数异常")
        require(i * PERIOD <= first <= last < (i + 1) * PERIOD and last - first >= n - 1, "窗口时刻不连续")
        require(first - i * PERIOD < 10 and (i or first == 0), "窗口起始时刻异常")
        gap = row["max_gap_ms"]
        require(gap <= 10 and last - first <= (n - 1) * gap, "窗口有缺拍")
        if rows:
            distance = (row["start_ms"] - rows[-1]["last_ms"]) & MASK
            require(0 < distance <= gap, "相邻窗口时刻不连续")
        require(all(count <= n for count in values[4:10]), "事件计数超过拍数")
        require(all(map(math.isfinite, values[10:])) and min(values[10:15] + values[19:]) >= 0,
                "窗口数值无效")
        require(row["mini_peak"] <= 80 and row["yaw_low"] <= row["yaw_high"] and
                row["pitch_low"] <= row["pitch_high"], "轴角或目标范围异常")
        for axis in ("yaw", "pitch"):
            peak2 = row[axis + "_peak"] ** 2
            require(peak2 * .9999 <= row[axis + "_sum2"] <= n * peak2 * 1.0001 + 1e-8,
                    "峰值与误差平方和不相容")
        rows.append(dict(row, window=i))
    kept = sum(row["count"] for row in rows)
    require(kept + first_index <= samples <= kept + first_index * PERIOD, "样本总数与覆盖范围不符")
    elapsed = (rows[-1]["last_ms"] - rows[0]["start_ms"]) & MASK
    end_gap = (stop - rows[-1]["last_ms"]) & MASK
    # 只判断能否进入后续比对；不替代同一工况、同一机械状态和独立视频检查。
    required = (1 << 0) | (1 << 2) | (1 << 3) | (1 << 14) | (1 << 15)
    released = reason == 1 and alarms == 0 and flags & required == required and not flags & (1 << 18)
    usable = bool(released and (wire >> 16) & 3 == 0 and end_gap <= 10 and elapsed >= 3998)
    return dict(session=session, generation=generation, reason=REASON[reason], alarms=alarms,
                end_flags=flags, end_wire=wire, session_samples=samples, kept_samples=kept,
                first_window=first_index, kept_ms=elapsed, end_gap_ms=end_gap, comparable=usable,
                metrics=metrics(rows), rows=rows)


def read_pair(info, folder):
    """前后两份身份必须和同一 ELF 一致；两份冻结区逐字节一致后再解码。"""
    expected = struct.pack("<12I", *info["expected"])
    before = (folder / "identity-before.bin").read_bytes()
    a = (folder / "motion-1.bin").read_bytes()
    b = (folder / "motion-2.bin").read_bytes()
    after = (folder / "identity-after.bin").read_bytes()
    require(before == after == expected, "前后身份与 ELF 不一致")
    require(a == b, "两次读取的冻结区不同")
    return dict(decode(a), build_id=info["build_id"], elf_sha256=info["sha256"],
                record_sha256=hashlib.sha256(a).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, required=True, help="本次测试对应的原始 ELF")
    parser.add_argument("--folder", type=Path, help="保存了两份身份和两份冻结区的目录；省略则只查 ELF")
    args = parser.parse_args()
    try:
        info = layout(args.elf)
        report = read_pair(info, args.folder) if args.folder else info
    except (OSError, ValueError, RuntimeError, struct.error) as exc:
        print(f"未通过：{exc}", file=sys.stderr)
        return 1
    print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if not args.folder or report["comparable"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
