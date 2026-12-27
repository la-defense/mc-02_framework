#!/usr/bin/env python3
"""只读解析SP诊断记录；探针读取复用ELF身份、RAM范围和运行态检查，不重试。"""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import struct
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "boards/mc02"))
import probe_snapshot_live as probe

MAGIC = 0x4F425331
SCALAR_NAMES = ("sequence", "magic", "schema_version", "accepted_count", "rejected_count",
                "crc_error_count", "expired_count", "disconnected_count", "last_frame_ms",
                "last_accepted_ms", "generation", "last_reject_mask", "fresh")
FRAME_NAMES = ("mode", "yaw_rad", "yaw_vel_rad_s", "yaw_acc_rad_s2", "pitch_rad",
               "pitch_vel_rad_s", "pitch_acc_rad_s2", "crc16")
FIELDS = {
    "sequence_before": probe.SnapshotField("vision_protocol_observer.sequence", "mdw", 32),
    "observer_words": probe.SnapshotField("vision_protocol_observer", "mdw", 32, 28),
    "sequence_after": probe.SnapshotField("vision_protocol_observer.sequence", "mdw", 32),
}

def decode(raw: dict) -> dict:
    """检查写入序号和格式后解码112字节；历史NaN以字符串显示，保留原字节。"""
    words = raw["observer_words"]
    if len(words) != 28:
        raise ValueError("诊断记录必须为28个32位字")
    data = struct.pack("<28I", *words) # 固定小端排列，包含结构末尾两字节补齐。
    result = dict(zip(SCALAR_NAMES, struct.unpack_from("<13I", data)))
    seq = result["sequence"]
    if seq & 1 or raw["sequence_before"] != seq or raw["sequence_after"] != seq:
        raise ValueError("读取期间记录变化；本次无效，未自动重试。停止发送后可另行读取")
    if result["magic"] != MAGIC or result["schema_version"] != 1:
        raise ValueError("诊断记录种类或版本不匹配")
    for name, offset in (("last_frame",52), ("sample",81)):
        values = struct.unpack_from("<2sB6fH", data, offset) # 紧密排列帧不能按结构体字对齐读取。
        result[name] = dict(zip(FRAME_NAMES, (str(v) if isinstance(v,float) and not math.isfinite(v)
                                             else v for v in values[1:])))
        result[name]["hex"] = data[offset:offset+29].hex()
    if result["fresh"] not in (0,1):
        raise ValueError("fresh字段不合法")
    if not result["fresh"] and any(data[81:110]):
        raise ValueError("过期记录的sample未清零")
    result["actuator_output"] = "absent" # 此诊断工具从不提交控制或内存写入。
    return result

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offline", type=Path, help="已保存的raw JSON，无探针访问")
    parser.add_argument("--elf", type=Path, help="对应诊断固件ELF")
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--readelf", default="arm-none-eabi-readelf")
    parser.add_argument("--port", type=int, default=4444, help="已启动的本机只读OpenOCD Telnet端口")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        if args.offline:
            raw = json.loads(args.offline.read_text(encoding="utf-8"))
            raw = raw.get("raw", raw)
            result = {"raw":raw, "decoded":decode(raw), "source":"offline"}
        else:
            if not args.elf:
                parser.error("在线只读需要显式--elf；工具不会启动探针、复位、烧录或停核")
            elf = str(args.elf.resolve())
            identity = probe.resolve_observation_identity(args.gdb,args.readelf,elf,8.0)
            if identity["expected"]["profile_name"] != "bench_safe":
                raise ValueError("仅接受bench_safe诊断固件")
            addresses = probe.resolve_symbol_addresses(args.gdb,elf,8.0,FIELDS,identity["ram_bounds"])
            raw, _ = probe.read_verified_snapshot(addresses,identity["identity_address"],
                identity["expected"],"127.0.0.1",args.port,5.0,FIELDS,identity["ram_bounds"])
            result = {"raw":raw, "decoded":decode(raw), "identity":identity["expected"], "source":"probe"}
        text = json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)
        if args.output:
            args.output.write_text(text+"\n",encoding="utf-8")
        print(text)
        return 0
    except (OSError, ValueError, KeyError, TypeError, struct.error, probe.ProbeIOError) as error:
        print(f"读取失败，未自动重试：{error}",file=sys.stderr)
        return 2

if __name__ == "__main__":
    raise SystemExit(main())
