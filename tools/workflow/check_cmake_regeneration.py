#!/usr/bin/env python3
"""在隔离副本检查增删源码后的CMake增量构建；只复制已跟踪输入，不接触板卡。"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tempfile
import time


ROOT_FILES = {
    "CMakeLists.txt",
    "tools/workflow/check_product_layout.py",
    "tools/workflow/branch_policy.py",
    "Basic_Framework_MC02.ioc",
    "tools/workflow/regenerate_mc02.py",
    "cmake/arm-none-eabi-toolchain.cmake",
    "cmake/mc02_firmware_sources.cmake",
    "CMakePresets.json",
    "tools/workflow/check_format_diagnostics.py",
    "STM32H723VGTx_FLASH.ld",
    "startup_stm32h723xx.s",
}
SOURCE_PREFIXES = (
    "tests/host/log_fakes/",
    "framework/",
    "Core/",
    "USB_DEVICE/",
    "Drivers/STM32H7xx_HAL_Driver/",
    "Drivers/CMSIS/Device/",
    "Drivers/CMSIS/Include/",
    "cmake/",
    "Middlewares/Third_Party/CMSIS-DSP-1.7.0/",
    "Middlewares/Third_Party/FreeRTOS/Source/",
    "Middlewares/Third_Party/SEGGER/RTT/",
    "Middlewares/Third_Party/SEGGER/Config/",
    "Middlewares/ST/",
    "bsp/",
    "modules/",
    "application/",
    "vehicle/",
    "docs/history/seasky/",
)
TARGET = "Basic_Framework_MC02_bench_safe.elf"


class CheckFailure(RuntimeError):
    pass


class Checker:
    def __init__(self, root: Path, work_dir: Path, args: argparse.Namespace) -> None:
        self.root = root.resolve()
        self.work_dir = work_dir.resolve()
        self.args = args
        self.source = self.work_dir / "source"
        self.incremental = self.work_dir / "incremental"
        self.logs = self.work_dir / "logs"
        self.logs.mkdir(parents=True, exist_ok=True)
        self.step = 0

    def run(
        self,
        label: str,
        command: list[str],
        *,
        cwd: Path | None = None,
        save_output: bool = True,
    ) -> str:
        self.step += 1
        log_path = self.logs / f"{self.step:02d}-{label}.log"
        try:
            result = subprocess.run(
                command,
                cwd=cwd,
                text=True,
                encoding="utf-8",
                errors="replace",
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                timeout=self.args.command_timeout,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            partial = exc.stdout or ""
            if isinstance(partial, bytes):
                partial = partial.decode("utf-8", errors="replace")
            log_path.write_text(
                f"$ {' '.join(command)}\n[TIMEOUT after {self.args.command_timeout}s]\n{partial}",
                encoding="utf-8",
            )
            raise CheckFailure(f"{label} timed out; see {log_path}") from exc
        log_output = result.stdout if save_output else "[command output summarized by the checker]\n"
        log_path.write_text(f"$ {' '.join(command)}\n[exit={result.returncode}]\n{log_output}", encoding="utf-8")
        if result.returncode:
            tail = "\n".join(result.stdout.splitlines()[-35:])
            raise CheckFailure(f"{label} failed; see {log_path}\n{tail}")
        return result.stdout

    def tracked_source_files(self) -> list[str]:
        result = subprocess.run(
            ["git", "-C", str(self.root), "ls-files", "-z"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
            timeout=30,
        )
        if result.returncode:
            raise CheckFailure(f"git ls-files failed: {result.stderr.decode(errors='replace')}")

        paths = set()
        for raw_path in result.stdout.split(b"\0"):
            if not raw_path:
                continue
            relative = raw_path.decode("utf-8", errors="surrogateescape").replace("\\", "/")
            relevant = relative in ROOT_FILES or relative.startswith(SOURCE_PREFIXES)
            source_path = self.root / Path(*PurePosixPath(relative).parts)
            if relevant and source_path.is_file():
                paths.add(relative)
        # 配置入口在当前工作副本中新建时也要纳入隔离回归，无需先暂存文件。
        for relative in ROOT_FILES:
            if (self.root / Path(*PurePosixPath(relative).parts)).is_file():
                paths.add(relative)
        return sorted(paths)

    def create_snapshot(self) -> None:
        self.source.mkdir(parents=True)
        files = self.tracked_source_files()
        if not files:
            raise CheckFailure("no tracked source files were selected for the fixture")
        for relative in files:
            source_path = self.root / Path(*PurePosixPath(relative).parts)
            destination = self.source / Path(*PurePosixPath(relative).parts)
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source_path, destination)
        print(f"Copied {len(files)} tracked build inputs to {self.source}", flush=True)

    def configure(self, build_dir: Path, label: str) -> None:
        command = [
            self.args.cmake,
            "-S", str(self.source),
            "-B", str(build_dir),
            "-G", self.args.generator,
            f"-DCMAKE_TOOLCHAIN_FILE={self.source / 'cmake/arm-none-eabi-toolchain.cmake'}",
            f"-DCMAKE_BUILD_TYPE={self.args.build_type}",
            "-DMC02_PROFILE=bench_safe",
            "-DMC02_BOARD_ROLE=single",
            "-DMC02_VISION_TRANSPORT=usb",
            "-DMC02_ENABLE_REFEREE_UI=OFF",
            "-DMC02_ENABLE_HEATER=OFF",
            "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
        ]
        self.run(label, command)

    @staticmethod
    def compile_metadata(build_dir: Path, source_dir: Path) -> dict[str, tuple[str, ...]]:
        database = build_dir / "compile_commands.json"
        if not database.is_file():
            raise CheckFailure(f"compile database is missing: {database}")
        root = source_dir.resolve()
        result: dict[str, tuple[str, ...]] = {}
        for entry in json.loads(database.read_text(encoding="utf-8")):
            source_path = (Path(entry.get("directory", build_dir)) / entry["file"]).resolve()
            try:
                relative = source_path.relative_to(root).as_posix()
            except ValueError:
                continue
            key = relative.casefold() if os.name == "nt" else relative
            command = entry.get("command", "")
            include_dirs = []
            for match in re.finditer(r'(?:^|\s)-I(?:\s+)?(?:"([^"]+)"|([^\s]+))', command):
                include_dir = Path(match.group(1) or match.group(2))
                if not include_dir.is_absolute():
                    include_dir = Path(entry.get("directory", build_dir)) / include_dir
                # 只有各自的构建目录可以折叠，指向另一个构建或夹具的路径必须保留。
                absolute = include_dir.resolve()
                if absolute == (build_dir / "generated").resolve():
                    normalized = "<build>/generated"
                else:
                    normalized = absolute.as_posix()
                include_dirs.append(normalized.casefold() if os.name == "nt" else normalized)
            result[key] = tuple(include_dirs)  # 头文件搜索次序也影响实际选中的配置。
        return result

    @staticmethod
    def same_generated_headers(left: Path, right: Path) -> None:
        """在比较相对路径以外，逐字节核对两个构建各自生成的配置。"""
        def headers(folder: Path) -> dict[str, bytes]:
            base = folder / "generated"
            return {item.relative_to(base).as_posix(): item.read_bytes() for item in base.rglob("*.h")}

        previous = headers(left)
        if not previous or previous != headers(right):
            raise CheckFailure("generated headers missing or different between incremental and clean builds")

    def assert_link_excludes(self, removed_sources: list[str], label: str) -> None:
        if not removed_sources:
            return
        output = self.run(
            f"{label}-ninja-link-inputs",
            [self.args.ninja, "-C", str(self.incremental), "-t", "commands", TARGET],
            save_output=False,
        )
        normalized = output.replace("\\", "/")
        link_lines = [
            line for line in normalized.splitlines()
            if re.search(r"\s-o\s+[^\s]*" + re.escape(TARGET) + r"(?:\s|$)", line)
        ]
        if not link_lines:
            raise CheckFailure(f"could not find the linker command for {TARGET}")
        link_log = self.logs / f"{self.step:02d}-{label}-link-command.log"
        link_log.write_text("\n".join(link_lines) + "\n", encoding="utf-8")
        link_command = "\n".join(link_lines)
        for source in removed_sources:
            relative = source.casefold() if os.name == "nt" else source
            object_suffix = relative + ".obj"
            if object_suffix.casefold() in link_command.casefold():
                raise CheckFailure(f"removed source remains in the link inputs: {source}")

    def stage(
        self,
        label: str,
        *,
        added: tuple[str, ...] = (),
        removed: tuple[str, ...] = (),
        excluded: tuple[str, ...] = (),
    ) -> None:
        print(f"[{label}] build existing directory, then compare against a fresh configure", flush=True)
        self.run(
            f"{label}-incremental-build",
            [self.args.cmake, "--build", str(self.incremental), "--parallel", str(self.args.jobs)],
        )

        current = self.compile_metadata(self.incremental, self.source)
        clean_dir = self.work_dir / f"clean-{self.step + 1:02d}-{label}"
        self.configure(clean_dir, f"{label}-clean-configure")
        clean = self.compile_metadata(clean_dir, self.source)
        self.same_generated_headers(self.incremental, clean_dir)

        added_keys = {path.casefold() if os.name == "nt" else path for path in added}
        removed_keys = {path.casefold() if os.name == "nt" else path for path in removed}
        excluded_keys = {path.casefold() if os.name == "nt" else path for path in excluded}
        current_sources = set(current)
        clean_sources = set(clean)
        missing = (clean_sources - current_sources) | (added_keys - current_sources)
        unexpected = (current_sources - clean_sources) | (removed_keys & current_sources) | (excluded_keys & current_sources)
        include_mismatches = {
            source: {
                "clean": clean[source],
                "incremental": current[source],
            }
            for source in current_sources & clean_sources
            if current[source] != clean[source]
        }
        if missing or unexpected or include_mismatches:
            raise CheckFailure(
                f"{label}: incremental source set differs from a clean configure; "
                f"missing={sorted(missing)}, unexpected={sorted(unexpected)}, "
                f"include_directories={dict(list(include_mismatches.items())[:2])}"
            )
        self.assert_link_excludes(list(removed + excluded), label)
        print(f"[{label}] PASS: {len(current_sources)} source paths and include directories match a clean configure", flush=True)

    def write_source(self, relative: str, contents: str) -> None:
        path = self.source / Path(*PurePosixPath(relative).parts)
        if path.exists():
            raise CheckFailure(f"fixture path already exists: {relative}")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(contents, encoding="utf-8")

    def edit_manifest(self, old: str, new: str) -> None:
        manifest = self.source / "cmake/mc02_firmware_sources.cmake"
        contents = manifest.read_text(encoding="utf-8")
        if old not in contents:
            raise CheckFailure(f"manifest entry was not found: {old}")
        manifest.write_text(contents.replace(old, new, 1), encoding="utf-8")

    def classify_portable(self, old: str, new: str) -> None:
        """模拟真实开发：可移植源码也要登记到独立编译目标，不能放宽固件的拒绝规则。"""
        cmake = self.source / "CMakeLists.txt"
        data = cmake.read_text(encoding="utf-8")
        marker = "set(MC02_OPTIONAL_PORTABLE_SOURCES\n"
        previous = f"    {old}\n" if old else ""
        updated = f"    {new}\n" if new else ""
        if data.count(marker + previous) != 1:
            raise CheckFailure("expected a single isolated portable source list")
        cmake.write_text(data.replace(marker + previous, marker + updated, 1), encoding="utf-8")

    @staticmethod
    def unique_source(relative: str) -> str:
        symbol = re.sub(r"[^A-Za-z0-9_]", "_", relative)
        return f"void mc02_cmake_regen_{symbol}(void) {{}}\n"

    def remove_file(self, relative: str) -> None:
        path = self.source / Path(*PurePosixPath(relative).parts)
        path.unlink()
        parent = path.parent
        while parent != self.source and parent.is_dir() and not any(parent.iterdir()):
            parent.rmdir()
            parent = parent.parent

    def move_file(self, source: str, destination: str) -> None:
        old = self.source / Path(*PurePosixPath(source).parts)
        new = self.source / Path(*PurePosixPath(destination).parts)
        if new.exists():
            raise CheckFailure(f"fixture destination already exists: {destination}")
        new.parent.mkdir(parents=True, exist_ok=True)
        old.replace(new)
        parent = old.parent
        while parent != self.source and parent.is_dir() and not any(parent.iterdir()):
            parent.rmdir()
            parent = parent.parent

    def run_all(self) -> None:
        self.create_snapshot()
        self.configure(self.incremental, "initial-configure")
        self.run(
            "initial-build",
            [self.args.cmake, "--build", str(self.incremental), "--parallel", str(self.args.jobs)],
        )
        # 新文件只有登记到显式清单后才加入；历史归档和模板始终排除。
        history_source = "docs/history/seasky/seasky_protocol.c"
        self.stage("baseline", excluded=(history_source,))

        unlisted = "application/mc02_cmake_regen_probe.c"
        self.write_source(unlisted, self.unique_source(unlisted))
        self.stage("ignore-unlisted-source", excluded=(unlisted,))

        common_marker = "set(MC02_APPLICATION_COMMON_C_SOURCES\n"
        self.edit_manifest(common_marker, common_marker + f"    {unlisted}\n")
        self.classify_portable("", unlisted)
        self.stage("register-source", added=(unlisted,))
        self.edit_manifest(f"    {unlisted}\n", "")
        self.remove_file(unlisted)
        self.classify_portable(unlisted, "")
        self.stage("unregister-source", removed=(unlisted,))

        old_source = "application/mc02_cmake_regen/nested/probe.c"
        new_source = "modules/mc02_cmake_regen/moved_probe.c"
        self.write_source(old_source, self.unique_source(old_source))
        self.edit_manifest(common_marker, common_marker + f"    {old_source}\n")
        self.classify_portable("", old_source)
        self.stage("register-nested-source", added=(old_source,))
        self.move_file(old_source, new_source)
        self.edit_manifest(f"    {old_source}\n", f"    {new_source}\n")
        self.classify_portable(old_source, new_source)
        self.stage("move-registered-source", added=(new_source,), removed=(old_source,))
        self.edit_manifest(f"    {new_source}\n", "")
        self.remove_file(new_source)
        self.classify_portable(new_source, "")
        self.stage("remove-registered-source", removed=(new_source,))

        header_a = "modules/mc02_cmake_header_a"
        header_b = "modules/mc02_cmake_header_b"
        header_name = "mc02_cmake_regen_header.h"
        # 扩展 include 目录只对板级实现开放；不能让通用目标继承板级头文件。
        board_marker = "set(MC02_BSP_C_SOURCES\n"
        header_source = "bsp/mc02_cmake_header_user/probe.c"
        self.write_source(f"{header_a}/{header_name}", "#define MC02_CMAKE_REGEN_VALUE 7\n")
        self.write_source(
            header_source,
            f'#include "{header_name}"\nint mc02_cmake_regen_header_user(void) '
            "{ return MC02_CMAKE_REGEN_VALUE; }\n",
        )
        self.edit_manifest(board_marker, board_marker + f"    {header_source}\n")
        include_marker = "set(MC02_EXTRA_INCLUDE_DIRS\n"
        self.edit_manifest(include_marker, include_marker + f"    {header_a}\n")
        self.stage("register-header-source-and-directory", added=(header_source,))
        self.move_file(f"{header_a}/{header_name}", f"{header_b}/{header_name}")
        self.edit_manifest(f"    {header_a}\n", f"    {header_b}\n")
        self.stage("move-registered-header-directory")
        self.edit_manifest(f"    {header_source}\n", "")
        self.edit_manifest(f"    {header_b}\n", "")
        self.remove_file(header_source)
        self.remove_file(f"{header_b}/{header_name}")
        self.stage("remove-header-source-and-directory", removed=(header_source,))

        # 模板不属于生成区。生成区出现意外文件必须在重构建时拒绝，而非静默忽略。
        template = "bsp/mc02_cmake_regen_probe_template.c"
        self.write_source(template, self.unique_source(template))
        self.stage("ignore-unlisted-template", excluded=(template,))
        self.remove_file(template)

        extra = "Core/Src/unreviewed_probe.c"
        self.write_source(extra, self.unique_source(extra))
        try:
            self.run("reject-unknown-generated-source", [self.args.cmake, "--build", str(self.incremental)])
        except CheckFailure as error:
            if "拒绝 MC-02 生成结果" not in str(error):
                raise
            print("[reject-unknown-generated-source] PASS: protected tree rejected the extra file")
        else:
            raise CheckFailure("an unknown generated source was silently accepted")
        finally:
            self.remove_file(extra)
        self.stage("recover-rejected-build", excluded=(extra,))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--generator", choices=("Ninja",), default="Ninja")
    parser.add_argument("--build-type", default="Debug")
    parser.add_argument("--cmake", default="cmake")
    parser.add_argument("--ninja", default="ninja")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--command-timeout", type=int, default=900)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    if not (root / "CMakeLists.txt").is_file():
        parser.error(f"CMake root not found from {root}")
    args.work_dir.mkdir(parents=True, exist_ok=True)
    run_dir = Path(tempfile.mkdtemp(prefix=f"run-{time.strftime('%Y%m%d-%H%M%S')}-", dir=args.work_dir))
    checker = Checker(root, run_dir, args)
    try:
        checker.run_all()
    except (CheckFailure, OSError, json.JSONDecodeError, subprocess.TimeoutExpired) as exc:
        failure_path = run_dir / "failure.txt"
        failure_path.write_text(f"{exc}\n", encoding="utf-8")
        print(f"FAIL: {exc}\nEvidence: {run_dir}", file=sys.stderr)
        return 1
    print(f"PASS: all incremental CMake source discovery checks passed\nEvidence: {run_dir}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
