#!/usr/bin/env python3
"""Read frozen MC-02 commissioning/gimbal IMU and DM traces over live SWD."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "boards/mc02"))
import probe_snapshot_live as live


ROOT = Path(__file__).resolve().parents[2]
DTCM_BOUNDS = (0x20000000, 0x20020000)
TRACE_MAGIC = 0x49545243
TRACE_VERSION = 1
TRACE_HEADER_WORDS = 8
TRACE_SLOT_COUNT = 2
TRACE_SLOT_META_WORDS = 7
TRACE_SAMPLE_WORDS = 55
TRACE_SAMPLES_PER_SLOT = 96
TRACE_ROW_OFFSET = TRACE_HEADER_WORDS * 4
TRACE_SLOT_BYTES = (TRACE_SLOT_META_WORDS + TRACE_SAMPLE_WORDS * TRACE_SAMPLES_PER_SLOT) * 4
TRACE_BYTES = TRACE_HEADER_WORDS * 4 + TRACE_SLOT_COUNT * TRACE_SLOT_BYTES
DM_EVENT_CAPACITY = 128
DM_EVENT_WORDS = 10
MAX_READ_WORDS = 128


def _tool_path(name: str) -> str:
    candidate = shutil.which(name)
    if candidate is None:
        raise live.ProbeIOError(f"required tool is not on PATH: {name}")
    return candidate


def _tool_elf_path(elf: Path, gdb: str, readelf: str) -> str:
    if not (gdb.lower().endswith(".exe") or readelf.lower().endswith(".exe")):
        return str(elf)
    if os.name == "nt":
        return str(elf.resolve())
    wslpath = shutil.which("wslpath")
    if wslpath is None:
        raise live.ProbeIOError("wslpath is required when Windows ELF tools are invoked from WSL")
    result = subprocess.run([wslpath, "-w", str(elf)], capture_output=True, text=True, check=False)
    if result.returncode != 0 or not result.stdout.strip():
        raise live.ProbeIOError("could not translate the ELF path for Windows GDB/readelf")
    return result.stdout.strip()


def _read_words(address: int, count: int, host: str, port: int, timeout: float) -> list[int]:
    words: list[int] = []
    block = 0
    offset = 0
    while offset < count:
        length = min(MAX_READ_WORDS, count - offset)
        key = f"block_{block:03d}"
        field = live.SnapshotField(
            f"((uint32_t *)&imu_attitude_trace_diag)[{offset}]", "mdw", 32, length
        )
        # 期限覆盖整条连接；每块独立连接，避免大记录在100kHz下耗尽5秒总预算。
        snapshot = live.read_snapshot(
            {key: address + offset * 4}, host, port, timeout, {key: field}, DTCM_BOUNDS
        )
        values = snapshot[key]
        if not isinstance(values, list) or len(values) != length:
            raise live.ProbeIOError("OpenOCD did not return a bounded word block")
        words.extend(values) # 仅拼接完整块；读取失败直接退出，不重试或发布残缺文件。
        offset += length
        block += 1
    if len(words) != count:
        raise live.ProbeIOError(f"read {len(words)} of {count} requested DTCM words")
    return words


def _read_scalar(address: int, host: str, port: int, timeout: float) -> int:
    fields = {"value": live.SnapshotField("imu_attitude_trace_diag.magic", "mdw", 32)}
    return int(live.read_snapshot({"value": address}, host, port, timeout, fields, DTCM_BOUNDS)["value"])


def _float_word(word: int) -> float | None:
    value = struct.unpack("<f", struct.pack("<I", word))[0]
    return value if math.isfinite(value) else None


def _signed(word: int) -> int:
    return word if word < 0x80000000 else word - 0x100000000


def _decode_sample(words: list[int]) -> dict:
    if len(words) != TRACE_SAMPLE_WORDS:
        raise live.ProbeIOError("IMU trace sample word count disagrees with version 1")
    floats = [_float_word(word) for word in words[11:43]]
    flags = words[43:55]
    return {
        "task_start_us": words[0],
        "acquisition_start_us": words[1],
        "acquisition_end_us": words[2],
        "acc_read_start_us": words[3],
        "acc_read_end_us": words[4],
        "gyro_read_start_us": words[5],
        "gyro_read_end_us": words[6],
        "filter_start_us": words[7],
        "filter_end_us": words[8],
        "sample_sequence": words[9],
        "sample_timestamp_ms": words[10],
        "raw_acc": floats[0:3],
        "raw_gyro": floats[3:6],
        "corrected_acc": floats[6:9],
        "corrected_gyro": floats[9:12],
        "quaternion": floats[12:16],
        "gyro_norm": floats[16],
        "acceleration_norm": floats[17],
        "innovation_score": floats[18],
        "innovation_threshold": floats[19],
        "state_variance": floats[20:26],
        "corrected_variance": floats[26:32],
        "acquisition_ok": flags[0],
        "sample_valid": flags[1],
        "filter_status": _signed(flags[2]),
        "filter_cause": _signed(flags[3]),
        "filter_mode": flags[4],
        "filter_valid": flags[5],
        "prediction_age_ms": flags[6],
        "imu_valid": flags[7],
        "safety_state": flags[8],
        "safety_faults": flags[9],
        "safety_generation": flags[10],
        "enable_requested": flags[11],
    }


def _decode_event(words: list[int]) -> dict:
    if len(words) != DM_EVENT_WORDS:
        raise live.ProbeIOError("DM event word count disagrees with version 1")
    keys = (
        "time_ms", "event", "tx_id", "rx_id", "command_sequence", "command_type",
        "command_result", "running", "protocol_enabled", "enable_transition_pending",
    )
    return dict(zip(keys, words))


def _verify_target(identity_info: dict, host: str, port: int, timeout: float) -> None:
    live.read_verified_snapshot(
        {}, identity_info["identity_address"], identity_info["expected"],
        host, port, timeout, {}, identity_info["ram_bounds"],
    )


def capture(args: argparse.Namespace) -> int:
    elf = args.elf.resolve()
    gdb = _tool_path(args.gdb)
    readelf = _tool_path(args.readelf)
    config = live._load_cmake_configuration(elf)
    cache_path = elf.parent / "CMakeCache.txt"
    cache_values = {}
    if cache_path.is_file():
        for line in cache_path.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith("MC02_COMMISSIONING_TARGET:") and "=" in line:
                cache_values["MC02_COMMISSIONING_TARGET"] = line.split("=", 1)[1]
    if config.get("MC02_PROFILE") != "commissioning" or cache_values.get("MC02_COMMISSIONING_TARGET") != "gimbal":
        raise live.ProbeIOError("ELF is not the commissioning/gimbal diagnostic profile")

    identity_info = live.resolve_observation_identity(
        gdb, readelf, str(elf), args.timeout, tool_elf=_tool_elf_path(elf, gdb, readelf)
    )
    trace_address, trace_size, _ = live._read_elf_symbol(str(elf), "imu_attitude_trace_diag")
    event_address, event_size, _ = live._read_elf_symbol(str(elf), "dm_mode_trace_diag")
    event_head_address, _, _ = live._read_elf_symbol(str(elf), "dm_mode_trace_head")
    event_count_address, _, _ = live._read_elf_symbol(str(elf), "dm_mode_trace_count")
    if trace_size != TRACE_BYTES or not DTCM_BOUNDS[0] <= trace_address < trace_address + trace_size <= DTCM_BOUNDS[1]:
        raise live.ProbeIOError("ELF IMU trace size or address disagrees with the approved DTCM layout")
    if event_size != DM_EVENT_CAPACITY * DM_EVENT_WORDS * 4 or not (
        DTCM_BOUNDS[0] <= event_address < event_address + event_size <= DTCM_BOUNDS[1]
    ):
        raise live.ProbeIOError("ELF DM event ring size or address is invalid")

    _verify_target(identity_info, args.host, args.telnet_port, args.timeout)
    print(f"ELF Build ID matches running target: {identity_info['build_id']}")
    print("Target remains running; waiting for frozen IMU trace slots.")
    deadline = time.monotonic() + args.wait_seconds
    last_capture_count = -1
    header_fields = {"header": live.SnapshotField("((uint32_t *)&imu_attitude_trace_diag)[0]", "mdw", 32, TRACE_HEADER_WORDS)}
    slot_meta_fields = {
        "slot0": live.SnapshotField("((uint32_t *)&imu_attitude_trace_diag.slot[0])[0]", "mdw", 32, TRACE_SLOT_META_WORDS),
        "slot1": live.SnapshotField("((uint32_t *)&imu_attitude_trace_diag.slot[1])[0]", "mdw", 32, TRACE_SLOT_META_WORDS),
    }
    slot_meta_addresses = {
        "slot0": trace_address + TRACE_ROW_OFFSET,
        "slot1": trace_address + TRACE_ROW_OFFSET + TRACE_SLOT_BYTES,
    }
    meta_snapshot = None
    while time.monotonic() < deadline:
        header = live.read_snapshot(
            {"header": trace_address}, args.host, args.telnet_port, args.timeout, header_fields, DTCM_BOUNDS
        )["header"]
        slots = live.read_snapshot(
            slot_meta_addresses, args.host, args.telnet_port, args.timeout, slot_meta_fields, DTCM_BOUNDS
        )
        if not isinstance(header, list) or len(header) != TRACE_HEADER_WORDS or any(
            not isinstance(slots[key], list) or len(slots[key]) != TRACE_SLOT_META_WORDS for key in slot_meta_fields
        ):
            raise live.ProbeIOError("IMU trace metadata has the wrong size")
        meta_snapshot = [*header, *slots["slot0"], *slots["slot1"]]
        if header[0] != TRACE_MAGIC or header[1] != TRACE_VERSION:
            raise live.ProbeIOError("running firmware does not publish the expected IMU trace format")
        capture_count = header[3]
        states = [meta_snapshot[8], meta_snapshot[15]]
        if capture_count != last_capture_count:
            print(f"Frozen trace slots: {capture_count}/{args.captures}; slot states={states}")
            last_capture_count = capture_count
        if capture_count >= args.captures or (capture_count > 0 and time.monotonic() + 1.0 >= deadline):
            break
        time.sleep(args.poll_seconds)

    if meta_snapshot is None or meta_snapshot[3] == 0:
        raise live.ProbeIOError("no trigger froze an IMU trace before timeout")

    frozen_slots = []
    for slot_index in range(TRACE_SLOT_COUNT):
        meta_offset = TRACE_HEADER_WORDS + slot_index * TRACE_SLOT_META_WORDS
        state, count, write_index, first_index, trigger_sequence, trigger_reason, post_remaining = meta_snapshot[
            meta_offset:meta_offset + TRACE_SLOT_META_WORDS
        ]
        if state != 2:
            continue
        if count != TRACE_SAMPLES_PER_SLOT or first_index >= TRACE_SAMPLES_PER_SLOT or post_remaining != 0:
            raise live.ProbeIOError(f"frozen slot {slot_index} metadata is inconsistent")
        frozen_slots.append({
            "slot": slot_index,
            "first_index": first_index,
            "trigger_sequence": trigger_sequence,
            "trigger_reason": trigger_reason,
            "write_index": write_index,
        })
    if not frozen_slots:
        raise live.ProbeIOError("capture count is nonzero but no slot is frozen")

    slot_results = []
    for meta in frozen_slots:
        slot_offset = TRACE_ROW_OFFSET + meta["slot"] * TRACE_SLOT_BYTES + TRACE_SLOT_META_WORDS * 4
        physical_words = _read_words(
            trace_address + slot_offset, TRACE_SAMPLE_WORDS * TRACE_SAMPLES_PER_SLOT,
            args.host, args.telnet_port, args.timeout,
        )
        rows = []
        for row_index in range(TRACE_SAMPLES_PER_SLOT):
            begin = row_index * TRACE_SAMPLE_WORDS
            rows.append(_decode_sample(physical_words[begin:begin + TRACE_SAMPLE_WORDS]))
        rows = rows[meta["first_index"]:] + rows[:meta["first_index"]]
        start_us = rows[0]["task_start_us"]
        for row in rows:
            row["elapsed_us"] = (row["task_start_us"] - start_us) & 0xFFFFFFFF
        slot_results.append({**meta, "samples": rows})

    event_head_before = _read_scalar(event_head_address, args.host, args.telnet_port, args.timeout)
    event_count_before = _read_scalar(event_count_address, args.host, args.telnet_port, args.timeout)
    event_words = _read_words(event_address, DM_EVENT_CAPACITY * DM_EVENT_WORDS, args.host,
                              args.telnet_port, args.timeout)
    event_head_after = _read_scalar(event_head_address, args.host, args.telnet_port, args.timeout)
    event_count_after = _read_scalar(event_count_address, args.host, args.telnet_port, args.timeout)
    if (event_head_before, event_count_before) != (event_head_after, event_count_after):
        raise live.ProbeIOError("DM event ring changed during read; retry after the robot is stable")
    event_count = min(event_count_after, DM_EVENT_CAPACITY)
    first_event = (event_head_after - event_count) % DM_EVENT_CAPACITY
    events = []
    for offset in range(event_count):
        event_index = (first_event + offset) % DM_EVENT_CAPACITY
        begin = event_index * DM_EVENT_WORDS
        events.append(_decode_event(event_words[begin:begin + DM_EVENT_WORDS]))

    _verify_target(identity_info, args.host, args.telnet_port, args.timeout)
    args.output.mkdir(parents=True, exist_ok=True)
    jsonl_path = args.output / "attitude-trace.jsonl"
    with jsonl_path.open("w", encoding="utf-8", newline="\n") as output:
        output.write(json.dumps({
            "type": "header",
            "build_id": identity_info["build_id"],
            "trace_format_version": TRACE_VERSION,
            "trigger_policy": meta_snapshot[7],
            "max_prediction_ms": meta_snapshot[4],
            "prediction_variance_ratio": _float_word(meta_snapshot[5]),
            "sample_count": meta_snapshot[6],
            "capture_count": meta_snapshot[3],
            "slots": [{key: value for key, value in slot.items() if key != "samples"} for slot in slot_results],
            "dm_event_count": event_count,
            "dm_event_head": event_head_after,
        }, allow_nan=False) + "\n")
        for slot in slot_results:
            output.write(json.dumps({"type": "slot", **{key: value for key, value in slot.items() if key != "samples"}}, allow_nan=False) + "\n")
            for sample in slot["samples"]:
                output.write(json.dumps({"type": "sample", "slot": slot["slot"], **sample}, allow_nan=False) + "\n")
        for event in events:
            output.write(json.dumps({"type": "dm_event", **event}, allow_nan=False) + "\n")
    digest = hashlib.sha256(jsonl_path.read_bytes()).hexdigest()
    print(f"Wrote {jsonl_path} ({digest})")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=ROOT / "build" / "MC02-0157" / "capture")
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--readelf", default="arm-none-eabi-readelf")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--telnet-port", type=int, default=4444)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--wait-seconds", type=float, default=45.0)
    parser.add_argument("--poll-seconds", type=float, default=0.5)
    parser.add_argument("--captures", type=int, choices=(1, 2), default=2)
    args = parser.parse_args()
    if args.wait_seconds <= 0.0 or args.poll_seconds <= 0.0 or args.timeout <= 0.0:
        parser.error("timeouts and polling interval must be positive")
    try:
        return capture(args)
    except (live.ProbeIOError, OSError, ValueError) as error:
        print(f"attitude-trace: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
