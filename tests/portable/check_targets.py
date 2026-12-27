#!/usr/bin/env python3
"""从两种真实 ARM 目标验证同一组源码。不生成应用配置，也不链接或烧录。"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
# 这些是验收依据，不从待检查的目标文件反推“期望值”。
EXPECTED = {
    "mc02": ("STM32H723VG", "STM32H723xx", "cortex-m7", "fpv5-d16", "ARM_MATH_CM7", "14", "FPv5/FP-D16"),
    "rm-c": ("STM32F407IG", "STM32F407xx", "cortex-m4", "fpv4-sp-d16", "ARM_MATH_CM4", "4", "VFPv4-D16"),
}
# 检查调用方确实引用生产接口，防止预处理把整段路径裁掉、只得到空对象。
CALLS = {
    "robot_can_bridge": {"CanTopicLinkInit", "CanTopicLinkService", "PlatformCanBusIsBound", "PlatformTimeNowMs"},
    "can_topic_link": {"CanTopicTransportInit", "PlatformCanRxRegister", "PlatformTimeNowMs"},
    "can_topic_transport": {"PlatformCanSubmitBatch"},
    "task_monitor": {"PlatformSchedulerIsRunning", "PlatformTaskDelayMs", "PlatformTimeNowMs"},
}
PUBLIC = (
    "application/topics", "application/vision",
    "framework/common/checksum", "framework/common/time", "framework/contracts",
    "framework/platform/api", "framework/modules/algorithm", "framework/modules/imu",
    "framework/modules/communication/can", "framework/modules/communication/vision",
    "framework/modules/communication/time_sync", "framework/runtime/can",
    "framework/runtime/log", "framework/runtime/messaging", "framework/runtime/safety",
    "framework/runtime/monitoring",
)
ENV = {key: value for key, value in os.environ.items() if key not in
       {"CPATH", "C_INCLUDE_PATH", "CPLUS_INCLUDE_PATH", "GCC_EXEC_PREFIX", "COMPILER_PATH"}}
ENV["LC_ALL"] = "C"


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def run(*command, stdin=None):
    """保留失败命令与原始诊断。只使用交叉工具链，不回退到主机 cc。"""
    result = subprocess.run(command, cwd=ROOT, env=ENV, text=True, input=stdin,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    require(result.returncode == 0, f"{shlex.join(map(str, command))}\n{result.stdout}")
    return result.stdout


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def target_flags(board):
    profile = ROOT / "framework/platform" / board / "target.json"
    data = json.loads(profile.read_text(encoding="utf-8"))
    actual = tuple(data[key] for key in ("part", "device", "cpu", "fpu", "dsp"))
    require(actual == EXPECTED[board][:5] and data["board"] == board and data["abi"] == "hard",
            f"{board}: 器件、内核或浮点 ABI 不符")
    return [f"-mcpu={data['cpu']}", "-mthumb", f"-mfpu={data['fpu']}", f"-mfloat-abi={data['abi']}",
            "-D" + data["device"], "-D" + data["dsp"]]


def check_object(board, attributes):
    """M4/M7 都是 v7E-M；仅看 CPU_arch 不能区分两种目标。"""
    expected = {"Type": "REL", "Machine": "ARM", "Tag_CPU_arch": "v7E-M",
                "Tag_THUMB_ISA_use": "Thumb-2", "Tag_ABI_VFP_args": "VFP registers",
                "Tag_FP_arch": EXPECTED[board][6]}
    for key, value in expected.items():
        require(re.search(rf"^\s*{key}:\s*{re.escape(value)}(?:\s|$)", attributes, re.M),
                f"{board}: 缺少 {key}={value}")


def dependencies(depfile, source, system):
    """-MD 也列出系统头。仓内只放行明确公开的目录，不放行其子目录。"""
    record = depfile.read_text(encoding="utf-8").replace("\\\n", " ")
    target, sep, paths = record.partition(":")
    require(sep and target == "unit", f"依赖文件无效：{depfile}")
    files = {(ROOT / name).resolve() for name in shlex.split(paths)}
    require((ROOT / source).resolve() in files, f"依赖缺少源文件：{source}")
    headers = []
    for path in sorted(files):
        require(path.is_file(), f"依赖已失效：{path}")
        if path.is_relative_to(ROOT):
            rel = path.relative_to(ROOT)
            if rel.as_posix() == source:
                continue
            startup = rel.as_posix() in {"framework/runtime/startup/platform_clock_guard.h",
                                         "framework/runtime/startup/platform_startup_wait.h"}
            require(startup or (rel.parent.as_posix() in PUBLIC and rel.suffix in {".h", ".def"}),
                    f"{source}: 禁止跨板、车型或替身依赖：{rel}")
            headers.append(rel.as_posix())
        else:
            require(any(path.is_relative_to(folder) for folder in system), f"未知外部依赖：{path}")
    require(headers, f"{source}: 没有工程头文件")
    return headers


def compile_row(board, role, sources, output):
    directory = output / board / role
    directory.mkdir(parents=True)
    compiler = "arm-none-eabi-gcc"
    flags = target_flags(board) + ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", f"-D{role}_BOARD"]
    flags.extend("-I" + name for name in PUBLIC)
    macros = run(compiler, *flags, "-dM", "-E", "-x", "c", "-", stdin="")
    for key, value in (("__ARM_ARCH_7EM__", "1"), ("__ARM_FP", EXPECTED[board][5]), ("__ARM_PCS_VFP", "1")):
        require(f"#define {key} {value}" in macros.splitlines(), f"{board}: 错误的 {key}")
    paths = run(compiler, *target_flags(board), "-v", "-E", "-x", "c", "-", stdin="")
    search = paths.split("#include <...> search starts here:")[-1].split("End of search list.")[0]
    system = [Path(p.strip()).resolve() for p in search.splitlines() if p.strip()]
    require(system and all(p.is_dir() and not p.is_relative_to(ROOT) for p in system), "系统头路径异常")
    (directory / "macros.txt").write_text(macros, encoding="utf-8")
    results = []
    for source in sources:
        stem = Path(source).stem
        obj, dep = directory / (stem + ".o"), directory / (stem + ".d")
        command = [compiler, *flags, "-MD", "-MF", str(dep), "-MT", "unit", "-c", source, "-o", str(obj)]
        run(*command)
        attributes = run("arm-none-eabi-readelf", "-h", "-A", obj)
        symbols = run("arm-none-eabi-nm", obj)
        (directory / (stem + ".txt")).write_text(attributes + symbols, encoding="utf-8")
        check_object(board, attributes)
        require(re.search(r"^[0-9a-f]+ T ", symbols, re.M), f"{source}: 缺少导出实现")
        missing = CALLS.get(stem, set()) - set(re.findall(r"^\s+U (\w+)$", symbols, re.M))
        require(not missing, f"{source}: 缺少调用 {sorted(missing)}")
        headers = dependencies(dep, source, system)
        results.append(dict(source=source, source_sha256=sha(ROOT / source), command=command,
                            object_sha256=sha(obj), headers=headers))
    (directory / "report.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print(f"{board} {role}: {len(results)} 个目标对象，架构、调用和实际头依赖通过")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=EXPECTED, help="只检查一块板；默认两块")
    parser.add_argument("--output", type=Path, default=ROOT / "build/portable", help="新建独立的报告子目录")
    args = parser.parse_args()
    sources = (HERE / "sources.txt").read_text(encoding="utf-8").splitlines()
    stems = {Path(f).stem for f in sources}
    require(len(stems) == len(sources) and set(CALLS) | {"controller", "platform_periodic"} <= stems,
            "存在同名对象或缺少必需的调用链")
    require(all(f.startswith(("application/topics/", "framework/")) and f.endswith(".c") and
                (ROOT / f).resolve().is_relative_to(ROOT) and not f.startswith("framework/platform/")
                for f in sources), "通用清单不得包含后端或测试源码")
    require(run("arm-none-eabi-gcc", "-dumpmachine").strip() == "arm-none-eabi", "不是裸机 ARM 工具链")
    args.output.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix="check-", dir=args.output.resolve()))
    print("对象及报告：", output, flush=True)
    (output / "compiler.txt").write_text(run("arm-none-eabi-gcc", "--version"), encoding="utf-8")
    for board in ([args.board] if args.board else EXPECTED):
        for role in ("GIMBAL", "CHASSIS"):
            compile_row(board, role, sources, output)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, subprocess.TimeoutExpired) as exc:
        raise SystemExit(str(exc)) from exc
