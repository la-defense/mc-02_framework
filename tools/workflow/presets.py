#!/usr/bin/env python3
"""集中维护官方固件构建预设、产物名和 CI 矩阵。

仓库的预设定义仍在 `CMakePresets.json`；本文件只补充“哪些预设要验证、
产物叫什么、按哪个 profile／role 检查”这些 CI 与本地脚本共用的信息。
`check_cmake` 会解析 CMakePresets，防止两边配置漂移。

用法：
    python3 tools/workflow/presets.py --list
    python3 tools/workflow/presets.py --github-matrix
    python3 tools/workflow/presets.py --check-cmake

退出状态：清单与 CMakePresets 不一致时返回 1。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class Preset:
    """一个需要构建和检查的固件配置。"""

    name: str
    profile: str
    role: str
    build_type: str
    diagnostics: str = ""


# robot 的实物参数尚未确认，只用于检查配置是否被拒绝。
OFFICIAL: tuple[Preset, ...] = (
    Preset("bench-debug", "bench_safe", "single", "Debug"),
    Preset("bench-rel", "bench_safe", "single", "RelWithDebInfo"),
    Preset("rcdiag-debug", "bench_safe", "single", "Debug", "rc"),
    Preset("rcdiag-rel", "bench_safe", "single", "RelWithDebInfo", "rc"),
    Preset("commission-observe-rcdiag-debug", "commissioning", "single", "Debug", "rc"),  # 显式选择的无动作遥控观察入口。
    Preset("identdiag-debug", "bench_safe", "single", "Debug", "ident"),  # 只登记电机反馈，不使能不发送。
    Preset("robot-single-debug", "robot", "single", "Debug"),
    Preset("robot-single-rel", "robot", "single", "RelWithDebInfo"),
    Preset("robot-chassis-debug", "robot", "chassis", "Debug"),
    Preset("robot-chassis-rel", "robot", "chassis", "RelWithDebInfo"),
    Preset("robot-gimbal-debug", "robot", "gimbal", "Debug"),
    Preset("robot-gimbal-rel", "robot", "gimbal", "RelWithDebInfo"),
)

# 默认构建及 CI 保留裸板基线。本机观察预设按名称选择。
BUILDABLE = tuple(preset for preset in OFFICIAL if preset.profile == "bench_safe")
MECANUM = (Preset("c-observe", "observe", "single", "RelWithDebInfo"),
           Preset("c-vision", "vision", "single", "RelWithDebInfo"))


def artifact_name(preset: Preset) -> str:
    """按 CMakeLists 的命名规则返回 ELF 文件名。"""
    if preset in MECANUM:
        return preset.name + ".elf"
    if preset.profile == "commissioning":
        suffix = "_rcdiag" if preset.diagnostics == "rc" else ""  # 观察固件在身份后标记启用的诊断。
        return f"Basic_Framework_MC02_commissioning_observe{suffix}.elf"
    if preset.diagnostics == "rc":
        return "Basic_Framework_MC02_rcdiag_bench_safe.elf"
    if preset.diagnostics == "ident":
        return "Basic_Framework_MC02_ident_bench_safe.elf"  # 只读电机识别固件有独立名字。
    if preset.profile == "bench_safe":
        return "Basic_Framework_MC02_bench_safe.elf"
    if preset.role == "single":
        return "Basic_Framework_MC02_robot.elf"
    if preset.role == "chassis":
        return "Basic_Framework_MC02_chassis_robot.elf"
    return "Basic_Framework_MC02_gimbal_robot.elf"


def profile_arguments(preset: Preset, build_dir: Path, elf: Path) -> list[str]:
    """构造检查脚本需要的参数，诊断预设额外声明 rc-diagnostics。"""
    arguments = [
        str(elf),
        "--profile", preset.profile,
        "--role", preset.role,
        "--build-dir", str(build_dir),
    ]
    if preset.profile == "commissioning":
        arguments.extend(("--commissioning-target", "observe"))  # 复核报告里的观察目标，避免误用运动 ELF。
    if preset.diagnostics == "rc":
        arguments.append("--rc-diagnostics")
    if preset.diagnostics == "ident":
        arguments.append("--motor-ident")  # 识别固件只允许登记反馈，禁止控制入口。
    return arguments


def product_is_configured(root: Path = ROOT) -> bool:
    """读取版本化产品身份；缺失或非布尔值时拒绝把它当成可构建产品。"""
    path = root / "vehicle" / "product.json"
    try:
        value = json.loads(path.read_text(encoding="utf-8"))["configured"]
    except (OSError, json.JSONDecodeError, KeyError) as error:
        raise ValueError(f"无法读取产品配置 {path}：{error}") from error
    if not isinstance(value, bool):
        raise ValueError(f"{path}: configured 必须是布尔值")
    return value


def is_mecanum(root: Path = ROOT) -> bool:
    """按当前树而非 Git 分支名分流；真实身份和受支持的板型在配置入口另行校验。"""
    path = root / "vehicle/product.json"
    return json.loads(path.read_text(encoding="utf-8")).get("product") == "mecanum"


def github_matrix(configured: bool | None = None) -> list[dict[str, str]]:
    """输出 GitHub Actions 的 include 矩阵。"""
    if not (product_is_configured() if configured is None else configured):
        return []  # 未配置分支没有可供 CI 构建的固件。
    matrix: list[dict[str, str]] = []
    for preset in (MECANUM if configured is None and is_mecanum() else BUILDABLE):
        row = asdict(preset)
        row["artifact"] = artifact_name(preset)
        matrix.append(row)
    return matrix


def _resolve(presets: dict[str, dict], name: str) -> dict:
    """沿 inherits 合并 cacheVariables，得到预设最终缓存值。"""
    preset = presets[name]
    merged: dict[str, object] = {}
    parent = preset.get("inherits")
    if parent:
        merged.update(_resolve(presets, parent))
    merged.update(preset.get("cacheVariables", {}))
    return merged


def check_cmake(path: Path | None = None, product_path: Path | None = None) -> list[str]:
    """核对 Python 清单和 CMakePresets 的 profile、角色、构建类型。"""
    path = path or ROOT / "CMakePresets.json"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        return [f"读取 {path} 失败：{error}"]
    # 临时预设可单独测试历史固件映射；实际仓库必须服从产品身份。
    if product_path is None and path.resolve() == (ROOT / "CMakePresets.json").resolve():
        product_path = ROOT / "vehicle" / "product.json"
    if product_path is not None:
        try:
            product = json.loads(product_path.read_text(encoding="utf-8"))
            configured = product["configured"]
            if not isinstance(configured, bool):
                return ["产品 configured 必须是布尔值"]
        except (OSError, json.JSONDecodeError, KeyError) as error:
            return [f"读取产品身份失败：{error}"]
        if not configured:
            names = {entry.get("name") for entry in data.get("configurePresets", [])}
            if names != {"framework-unconfigured"} or data.get("buildPresets"):
                return ["未配置产品只能保留 framework-unconfigured 配置入口，不能声明固件构建预设"]
            return []
        if product.get("product") == "mecanum":
            configs = {row["name"]: row for row in data.get("configurePresets", [])}
            builds = {row["name"]: row.get("configurePreset") for row in data.get("buildPresets", [])}
            if (set(configs) != {"f407", "c-observe", "c-vision"} or
                    builds != {p.name: p.name for p in MECANUM} or not configs["f407"].get("hidden") or
                    configs["f407"].get("toolchainFile") != "${sourceDir}/vehicle/mecanum_robot/cmake/arm.cmake"):
                return ["麦轮步兵只允许同名配对的 c-observe、c-vision 和专用 F407 工具链"]
            for p in MECANUM:
                if configs[p.name].get("inherits") != "f407":
                    return [f"{p.name} 必须继承 f407"]
                values = _resolve(configs, p.name)
                if (values.get("C_PROFILE") != p.profile or values.get("CMAKE_BUILD_TYPE") != p.build_type
                        or values.get("MI_PRESET") != "${presetName}"):
                    return [f"{p.name} 的身份或执行模式不匹配"]
            return []
    presets = {entry["name"]: entry for entry in data.get("configurePresets", [])}
    errors: list[str] = []
    for preset in OFFICIAL:
        if preset.name not in presets:
            errors.append(f"CMakePresets 缺少预设 {preset.name}")
            continue
        values = _resolve(presets, preset.name)
        expected = {
            "MC02_PROFILE": preset.profile,
            "MC02_BOARD_ROLE": preset.role,
            "CMAKE_BUILD_TYPE": preset.build_type,
        }
        if preset.profile == "commissioning":
            expected.update({
                "MC02_COMMISSIONING_TARGET": "observe",  # 只允许此入口生成观察目标。
                "MC02_BENCH_RC_DIAGNOSTICS": "ON",  # 检查实际继承来的遥控观察开关。
                "MC02_ENABLE_HEATER": "OFF",  # 保证继承后的加热输出关闭。
            })
        for key, value in expected.items():
            if str(values.get(key)) != value:
                errors.append(
                    f"{preset.name}: {key} 为 {values.get(key)!r}，清单为 {value!r}"
                )
        if preset.name not in {
            entry.get("name") for entry in data.get("buildPresets", [])
        }:
            errors.append(f"CMakePresets 缺少构建预设 {preset.name}")
    return errors


def selected(names: str | None, *, mecanum: bool = False) -> list[Preset]:
    """按逗号分隔的名称筛选预设；未知名称抛 ValueError。"""
    if not names:
        return list(MECANUM if mecanum else BUILDABLE)
    wanted = [item.strip() for item in names.split(",") if item.strip()]
    lookup = {preset.name: preset for preset in (MECANUM if mecanum else OFFICIAL)}
    unknown = [name for name in wanted if name not in lookup]
    if unknown:
        raise ValueError("未知预设：" + "、".join(unknown))
    return [lookup[name] for name in wanted]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="官方固件预设清单")
    parser.add_argument("--list", action="store_true", help="按行列出预设与产物")
    parser.add_argument("--github-matrix", action="store_true", help="输出 GitHub Actions 矩阵")
    parser.add_argument("--check-cmake", action="store_true", help="核对 CMakePresets")
    parser.add_argument("--buildable-list", action="store_true", help="列出当前允许构建的预设名")
    args = parser.parse_args(argv)
    if args.buildable_list:
        print("\n".join(row["name"] for row in github_matrix()))
        return 0
    if args.check_cmake:
        errors = check_cmake()
        if errors:
            print("\n".join(errors), file=sys.stderr)
            return 1
        print("预设清单与 CMakePresets 一致")
        return 0
    if args.github_matrix:
        print(json.dumps(github_matrix(), ensure_ascii=False))
        return 0
    try:
        configured = product_is_configured()
    except ValueError as error:
        print(str(error), file=sys.stderr)
        return 1
    if not configured:
        print("当前产品未配置：没有可构建固件预设；主机测试请使用 tests/host。")
        return 0
    for preset in (MECANUM if is_mecanum() else OFFICIAL):
        print(f"{preset.name}\t{preset.profile}\t{preset.role}\t{preset.build_type}\t{artifact_name(preset)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
