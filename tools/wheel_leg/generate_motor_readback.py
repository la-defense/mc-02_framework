#!/usr/bin/env python3
"""把轮腿截图参数记录生成为只读C表，不生成电机初始化或使能代码。

JSON是唯一编辑来源。默认写生成头；--check仅比较内容，不修改文件。
原图只留本机。公开检出核对摘要清单；有本机原图库或指定 --require-originals 时逐张读取核对。
"""
from __future__ import annotations

import argparse
from decimal import Decimal, InvalidOperation
import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_INPUT = ROOT / "application/config/wheel_leg_robot/motor_readback.json"
DEFAULT_OUTPUT = DEFAULT_INPUT.with_name("hip_motor_readback.h")
SOURCE_INDEX = DEFAULT_INPUT.with_name("source_images.sha256")
MEDIA_DIR = Path(".assets/wheel_leg_dm8009")
LABELS = ("LF", "RF", "RB", "LB")


def number(value) -> Decimal:
    """只接受有限十进制值；不把空白或NaN解释成0。"""
    try:
        result = Decimal(str(value))
    except InvalidOperation as error:
        raise ValueError(f"Invalid decimal: {value!r}") from error
    if not result.is_finite():
        raise ValueError("Non-finite value is not a motor parameter")
    return result


def source_digests(root: Path = ROOT, *, require_originals: bool = False) -> tuple[dict[str, str], int]:
    """返回文件名到 SHA256 的映射和实际核对的原图数量。不会下载或创建原图。"""
    root = root.resolve()
    # 没有原图库的公开检出才只比对清单。有目录却缺文件时必须报错，不能退回清单。
    check_files = require_originals or (root / MEDIA_DIR).exists()
    index = {}
    for line in SOURCE_INDEX.read_text(encoding="utf-8").splitlines():
        digest, _, key = line.partition("  ")
        if not re.fullmatch(r"[0-9a-f]{64}", digest) or key in index:
            raise ValueError("Invalid or duplicate source digest")
        if not re.fullmatch(r"\.assets/wheel_leg_dm8009/(?:poses/|static/)?[A-Za-z0-9_]+\.(?:png|jpg)", key):
            raise ValueError("Unexpected image path in source index")
        if check_files:
            image = root / key
            if image.resolve() != image or not image.is_file():
                raise ValueError(f"Missing original or unexpected link: {key}")
            if hashlib.sha256(image.read_bytes()).hexdigest() != digest:
                raise ValueError(f"Source image SHA256 mismatch: {key}")
        index[key] = digest
    if not index:
        raise ValueError("Empty source index")
    return index, len(index) if check_files else 0


def load_record(path: Path) -> dict:
    """检查四个位置、独立ID、只读标记、量程及截图摘要，成功返回记录。"""
    sources, _ = source_digests()
    return _read_record(path, sources)


def _read_record(path: Path, sources: dict[str, str]) -> dict:
    """将读值表中每条记录的来源与独立清单核对，保留 C 表生成算法。"""
    record = json.loads(path.read_text(encoding="utf-8"))
    if record["schema_version"] != 2 or record["model"] != "DM8009":
        raise ValueError("Unsupported readback schema/model")
    for flag in ("runtime_outputs_enabled", "runtime_driver_binding_enabled", "driver_profile_compatible"):
        if record[flag] is not False:
            raise ValueError("This record must not enable runtime motor output or claim driver compatibility")
    motors = record["hips"]
    if tuple(motor["label"] for motor in motors) != LABELS:
        raise ValueError("Expected LF/RF/RB/LB exactly once, in that order")
    shared = record["shared_ui_readback"]
    if type(shared["control_mode_code"]) is not int or shared["control_mode_code"] != 1 or shared["control_mode_label"] != "MIT":
        raise ValueError("This readback describes MIT mode only")
    if type(shared["pole_pairs"]) is not int or not 1 <= shared["pole_pairs"] <= 65535:
        raise ValueError("Pole pairs must be a positive integer")
    for key in ("pmax_rad", "vmax_rad_s", "tmax_nm", "internal_reduction_ratio"):
        if number(shared[key]) <= 0:
            raise ValueError("Protocol range and reduction must be positive")
    for field in ("can_id", "reported_master_id"):
        ids = [motor[field] for motor in motors]
        if len(set(ids)) != 4 or any(type(value) is not int or not 0 <= value <= 0x7ff for value in ids):
            raise ValueError("Each ID must be a distinct standard CAN identifier")
    for motor in motors:
        if motor["controller"] != "MC-02" or motor["can_bus_number"] != 1:
            raise ValueError("Hip motors belong to MC-02 CAN1, not the interboard bus")
        for field in ("phase_resistance_mohm", "phase_inductance_uh", "flux_linkage_wb", "identified_inertia_kg_m2"):
            if number(motor[field]) <= 0:
                raise ValueError("Electrical/identified values must be positive")
        for field in ("viscous_coefficient_raw", "speed_limit_raw", "velocity_kp_raw", "velocity_ki_raw"):
            number(motor[field])
        rate = motor["observed_can_bitrate_bps"]
        if rate is not None and (type(rate) is not int or rate <= 0):
            raise ValueError("Unknown bitrate must be null, not zero or serial baud")
        configured_rate = motor["reported_configured_can_bitrate_bps"]
        if type(configured_rate) is not int or not 0 < configured_rate <= 0xffffffff:
            raise ValueError("User-confirmed configured bitrate must fit a positive uint32; it is separate from tool detection")
        for key in ("firmware_revision", "bootloader_revision", "sub_version", "can_baud_dropdown"):
            value = motor[key]
            if value is not None and (not isinstance(value,str) or not value.strip()):
                raise ValueError("Per-motor UI version/dropdown must be nonblank text or null")
        # 新读数不抹去旧图；逐张核对该电机当前及历次来源，禁止跨位置混用。
        for reading in [motor, *motor.get("previous_readbacks", [])]:
            if reading["label"] != motor["label"]:
                raise ValueError("Historical readback belongs to a different motor")
            key = reading["source_image"]["file"]
            # 换成另一台电机的合法文件及其摘要，也不能通过同一位置的检查。
            if key not in sources or Path(key).stem.split("_")[0].upper() != motor["label"]:
                raise ValueError("Source image from another motor or missing from index")
            if sources[key] != reading["source_image"]["sha256"]:
                raise ValueError("Source image SHA256 mismatch")
    return record


def literal(value) -> str:
    """输出不带表达式的C浮点常量，避免原始字符串变成代码。"""
    text = format(number(value), "f")
    return text + ("f" if "." in text else ".0f")


def render(record: dict, digest: str) -> str:
    """分别导出用户确认配置与工具识别；不提供方向、零点或运行许可。"""
    shared = record["shared_ui_readback"]
    text = '''/** @file hip_motor_readback.h
 * @brief 由motor_readback.json生成的DM8009只读参数，不是运行电机配置。
 * @note 不得手改；运行tools/wheel_leg/generate_motor_readback.py更新。
 * 逐实例只接收适配见hip_dm_config；实帧、方向和零点仍待验证，不能据此使能。
 */
#ifndef WHEEL_LEG_HIP_MOTOR_READBACK_H
#define WHEEL_LEG_HIP_MOTOR_READBACK_H
#include <stdint.h>
#define WHEEL_LEG_HIP_READBACK_COUNT 4u
#define WHEEL_LEG_RUNTIME_OUTPUTS_ENABLED 0u
#define WHEEL_LEG_RUNTIME_DRIVER_BINDING_ENABLED 0u
#define WHEEL_LEG_DRIVER_PROFILE_COMPATIBLE 0u
#define WHEEL_LEG_HIP_DIRECTIONS_CONFIRMED 0u
#define WHEEL_LEG_HIP_ZERO_OFFSETS_CONFIRMED 0u
'''
    text += f'#define WHEEL_LEG_HIP_READBACK_JSON_SHA256 "{digest}"\n'
    text += f'#define WHEEL_LEG_HIP_POSITION_MAPPING_CONFIRMED {int(record["position_mapping_confirmed"])}u\n'
    text += f'#define WHEEL_LEG_HIP_REPORTED_CONTROL_MODE {shared["control_mode_code"]}u\n'
    text += f'#define WHEEL_LEG_HIP_REPORTED_POLE_PAIRS {shared["pole_pairs"]}u\n'
    text += '''typedef struct {
    const char *position; /**< LF/RF/RB/LB，用户确认的物理位置，不含转向符号。 */
    uint16_t can_id,reported_master_id; /**< 截图读值；尚未用真实反馈帧核对。 */
    uint8_t mc02_can_bus; /**< 本车髋关节仅接MC-02 CAN1。 */
    uint32_t observed_can_bitrate_bps; /**< 0为工具未识别，不等于实际速率未知；配置速率另存。 */
    float pmax_rad,vmax_rad_s,tmax_nm; /**< MIT映射最大绝对值，不是机械限位或安全输出限幅。 */
    float internal_reduction_ratio; /**< 界面内部减速比，与JSON中的齿轮系数分开记录。 */
    float phase_resistance_ohm,phase_inductance_h,flux_linkage_wb; /**< 电阻/电感已由mΩ/µH换到SI单位。 */
    float viscous_coefficient_raw; /**< 界面未显示单位，暂不进入动力学模型。 */
    float identified_inertia_kg_m2; /**< 电机辨识惯量，参考轴待确认，不能替代整车/腿惯量。 */
    float speed_limit_raw; /**< 界面“限速”原值，单位待核实，不等于VMAX。 */
    float velocity_kp_raw,velocity_ki_raw; /**< 界面速度环参数，不是MIT报文KP/KD。 */
    uint32_t configured_can_bitrate_bps; /**< 用户确认的实际速率；四台1M，不由识别状态回退。 */
} WheelLegHipReadback_t;
/** @brief 取得四台电机的只读截图参数，顺序为LF/RF/RB/LB。
 * @return 长期有效的4项常量表；没有初始化、写参数、发CAN或运动使能副作用。
 */
static inline const WheelLegHipReadback_t *WheelLegHipReadbackTable(void)
{
    static const WheelLegHipReadback_t motors[WHEEL_LEG_HIP_READBACK_COUNT] = {
'''
    for motor in record["hips"]:
        values = [shared[key] for key in ("pmax_rad", "vmax_rad_s", "tmax_nm", "internal_reduction_ratio")]
        electrical = [number(motor["phase_resistance_mohm"]) / 1000,
                      number(motor["phase_inductance_uh"]) / 1000000, motor["flux_linkage_wb"]]
        raw = [motor[key] for key in ("viscous_coefficient_raw", "identified_inertia_kg_m2", "speed_limit_raw", "velocity_kp_raw", "velocity_ki_raw")]
        text += f'        {{"{motor["label"]}",{motor["can_id"]}u,{motor["reported_master_id"]}u,1u,{motor["observed_can_bitrate_bps"] or 0}u,\n'
        for group in (values, electrical, raw):
            text += '            ' + ','.join(literal(value) for value in group) + ',\n'
        text += f'            {motor["reported_configured_can_bitrate_bps"]}u,\n'
        text += '        },\n'
    return text + '    };\n    return motors;\n}\n#endif\n'


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--require-originals", action="store_true", help="必须有完整本机原图库，逐张核对 SHA256")
    args = parser.parse_args()
    sources, verified = source_digests(require_originals=args.require_originals)
    record = _read_record(args.input, sources)
    print(f"Local originals verified: {verified}/{len(sources)}" if verified else
          "Manifest only: no local originals verified")
    # 文本读取统一使用LF，避免Git在Windows转换换行后让同一记录失配。
    text = render(record, hashlib.sha256(args.input.read_text(encoding="utf-8").encode("utf-8")).hexdigest())
    if args.check:
        if not args.output.exists() or args.output.read_text(encoding="utf-8") != text:
            raise ValueError("Generated header is stale; regenerate from the JSON record")
        print("Readback record and generated passive C header match")
    else:
        args.output.write_text(text, encoding="utf-8")
        print(f"Generated passive readback header: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
