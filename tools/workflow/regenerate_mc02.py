"""MC-02 外设代码的生成与验收。仅命令行生成到新目录，不连接板卡。

普通构建只需 Python。需要重新生成时，在安装了指定 CubeMX 的 Windows
上运行 --regenerate；--restore 只补齐缺失文件，绝不覆盖已有的不同内容。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[2]
BOARD = ROOT / "framework/platform/mc02"
PROJECT = BOARD / "cubemx"
STARTUP = BOARD / "startup"
TRANSPORT = ROOT / "framework/runtime/usb/usb_transport.h"
REVIEW = BOARD / "regeneration"
IOC = "Basic_Framework_MC02.ioc"
PATCH = "mc02.patch"
LOCK = "recipe.json"
CODE_DIRS = ("Core", "USB_DEVICE")


class Rejected(ValueError):
    """版本、输入、保护或产物不符，不能交付。"""


def require(condition: bool, message: str) -> None:
    if not condition:
        raise Rejected(message)


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def text_bytes(path: Path) -> bytes:
    return path.read_bytes().replace(b"\r\n", b"\n")


def inventory(base: Path, folders: tuple[str, ...]) -> dict[str, Path]:
    """目录内不接收符号链接或额外的文件；缺少整个目录也能检测。"""
    files = {}
    for folder in folders:
        root = base / folder
        require(not root.is_symlink(), f"禁止替换目录：{root}")
        for path in root.rglob("*"):
            require(not path.is_symlink(), f"禁止符号链接：{path}")
            if path.is_file():
                files[path.relative_to(base).as_posix()] = path
    return files


def sdk_signature(project: Path) -> dict[str, str | int]:
    """检查在库 SDK，不从 CubeMX 输出目录复制 Drivers 或 Middlewares。"""
    files = inventory(project, ("Drivers", "Middlewares"))
    summary = hashlib.sha256()
    for name, path in sorted(files.items()):
        data = path.read_bytes()
        if b"\0" not in data[:8000]:
            data = data.replace(b"\r\n", b"\n")
        summary.update(name.encode("utf-8") + b"\0" + hashlib.sha256(data).digest())
    return {"files": len(files), "sha256": summary.hexdigest()}


def destination(raw_name: str) -> str:
    require(bool(re.fullmatch(r"(Inc/[\w.]+\.h|Src/[\w.]+\.c)", raw_name)), f"未知路径：{raw_name}")
    name = raw_name.split("/")[-1]
    if name.startswith("usb"):
        folder = "Target" if name.startswith("usbd_conf.") else "App"
        return f"USB_DEVICE/{folder}/{name}"
    return "Core/" + raw_name


def normalize(raw: bytes) -> bytes:
    """只统一换行、行首制表符、行尾空白、生成器自动填的版权年份。"""
    text = raw.decode("utf-8")
    text = re.sub(r"(?m)^(  \* Copyright \(c\) )20[2-9]\d( STMicroelectronics\.)$",
                  r"\g<1>2026\g<2>", text.replace("\r\n", "\n"))
    lines = [re.sub(r"^[ \t]+", lambda m: m[0].expandtabs(4), line.rstrip())
             for line in text.splitlines()]
    return ("\n".join(lines).rstrip() + "\n").encode("utf-8")


def read_recipe(project: Path = PROJECT, review: Path = REVIEW) -> dict:
    recipe = json.loads((review / LOCK).read_text(encoding="utf-8"))
    require(recipe["schema"] == 1 and len(recipe["raw"]) == 31, "未知生成规则或原始文件数量")
    require({destination(k) for k in recipe["raw"]} == set(recipe["generated"]), "文件对应表不完整")
    ioc = text_bytes(project / IOC)
    require(digest(ioc) == recipe["ioc_sha256"], "工程输入已改变；请先独立审查 .ioc")
    require(digest(text_bytes(review / PATCH)) == recipe["patch_sha256"], "适配补丁未通过版本检查")
    values = dict(line.split("=", 1) for line in ioc.decode().splitlines() if "=" in line)
    for name, value in {"MxCube.Version": recipe["generator"], "MxDb.Version": recipe["database"],
                        "ProjectManager.FirmwarePackage": recipe["template"],
                        "ProjectManager.LastFirmware": "false", "NVIC.TimeBaseIP": "TIM23",
                        "ProjectManager.DeviceId": "STM32H723VGTx"}.items():
        require(values.get(name) == value, f"工程属性不匹配：{name}")
    for pin in ("PC13", "PC14-OSC32_IN", "PC15-OSC32_OUT", "PB10", "PB11"):
        require(values.get(pin + ".Signal") == "GPIO_Output" and
                values.get(pin + ".PinState") == "GPIO_PIN_RESET", f"{pin} 必须是初始低电平输出")
    require(b"I2C2" not in ioc and b"FREERTOS" not in ioc, "不能接管保留引脚或板级调度器")
    return recipe


def validate_outputs(project: Path, recipe: dict, allow_missing: bool = False) -> list[str]:
    """校验已有输出。仅在明确恢复时，允许缺文件，不允许覆盖改动。"""
    files = inventory(project, CODE_DIRS)
    expected = recipe["generated"]
    extra = sorted(set(files) - set(expected))
    missing = sorted(set(expected) - set(files))
    require(not extra, f"出现额外的生成文件：{extra}")
    require(not missing or allow_missing, f"缺少生成文件：{missing}")
    for name, path in files.items():
        require(digest(text_bytes(path)) == expected[name], f"已生成源码偏离审定版本：{name}")
    return missing


def ordered(body: str, tokens: list[str]) -> None:
    pos = 0
    for token in tokens:
        at = body.find(token, pos)
        require(at >= 0, f"启动步骤丢失或顺序错误：{token}")
        pos = at + len(token)


def check_startup(startup: Path = STARTUP, transport: Path = TRANSPORT) -> None:
    def code(path: Path) -> str:
        text = path.read_text(encoding="utf-8")
        return re.sub(r"\s+", "", re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S))

    entry = code(startup / "board_entry.c").partition("intmain(void)")[2]
    ordered(entry, ["BSP_SafetyStartupLatchOutputsOff();", "HAL_Init()", "SystemClock_Config();",
                    "if(!BSPStartupProtectionInit())", "MX_GPIO_Init();", "MX_DMA_Init();",
                    "PlatformFeaturePeripheralsInit();", "RobotInit()", "PlatformPeripheralStartupFinish()",
                    "BSP_WatchdogFeed();", "if(!MX_FREERTOS_Init())", "osKernelStart()"])
    for name in ("MX_USB_DEVICE_Init", "MX_I2C2_Init", "MX_OCTOSPI2_Init"):
        require(name not in entry, f"启动入口不能直接调用 {name}")
    scheduler = code(startup / "scheduler.c")
    require("staticStackType_tdefault_task_stack[USB_TRANSPORT_TASK_STACK_WORDS];" in scheduler and
            "staticStaticTask_tdefault_task_control;" in scheduler and
            "osThreadStaticDef(defaultTask,StartDefaultTask,osPriorityNormal,0,"
            "USB_TRANSPORT_TASK_STACK_WORDS,default_task_stack,&default_task_control)" in scheduler,
            "默认任务必须使用专属的静态栈和控制块")
    require("#defineUSB_TRANSPORT_TASK_STACK_WORDS1280u" in code(transport), "默认任务栈不是 1280 字")
    config = code(startup / "include/FreeRTOSConfig.h")
    require("#defineconfigSUPPORT_STATIC_ALLOCATION1" in config and
            "#defineconfigCHECK_FOR_STACK_OVERFLOW2" in config, "静态分配或栈溢出检测未启用")
    task = scheduler.partition("voidStartDefaultTask(voidconst*argument){")[2]
    ordered(task, ["RobotStartupRun()", "MX_USB_DEVICE_Init();", "for(;;)", "USBTransportProcess()"])
    require(task.count("MX_USB_DEVICE_Init();") == 1, "默认任务的 USB 初始化次数必须是一次")


def apply_review(raw: Path, result: Path, recipe: dict, review: Path = REVIEW) -> None:
    """先对照所有原始文件，再在临时副本应用审定差异并逐项复查。"""
    require({p.name for p in raw.iterdir()} == {"Inc", "Src"}, "原始生成目录出现意外项目")
    files = inventory(raw, ("Inc", "Src"))
    require(set(files) == set(recipe["raw"]), "CubeMX 输出文件集合改变")
    result.mkdir()  # 不复用已有成果，也不接触用户工作树。
    for name, path in files.items():
        data = normalize(path.read_bytes())
        require(digest(data) == recipe["raw"][name], f"未知 CubeMX 输出：{name}")
        target = result / destination(name)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    patch = text_bytes(review / PATCH)
    require(digest(patch) == recipe["patch_sha256"], "应用前发现适配补丁改变")
    env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
    env["GIT_CEILING_DIRECTORIES"] = str(result.parent.resolve())
    for options in (["--check"], []):
        subprocess.run(["git", "-c", "core.autocrlf=false", "apply", "--no-index",
                        "--whitespace=nowarn", *options, "-"], cwd=result, input=patch, env=env, check=True)
    validate_outputs(result, recipe)


def review_log(text: str) -> None:
    """不以进程返回值代替生成成功。已知 USB 模板提示仅在校验全套字节后可接受。"""
    body = re.split(r"(?m)^generate code ", text, maxsplit=1)
    require(len(body) == 2 and "Code succesfully generated under " in body[-1]
            and re.search(r"(?m)^OK\s*$", body[-1]) is not None, "没有完整的生成结束标志")
    versions = re.findall(r"New firmware version: ([^,\r\n]+?) Old firmware version:", text)
    require(bool(versions) and set(versions) == {"STM32Cube FW_H7 V1.13.1"},
            "生成器切换了外设模板版本或没有报告版本")
    for line in body[-1].splitlines():
        if "[ERROR]" in line:
            require(re.search(r"SWIPConfigModel:\d+ - Object \(RefParameter\) name : "
                              r"DEVICE_SERIAL[012]_CDC_HS  is not a String or a Boolean\s*$", line) is not None,
                    f"未审定的生成错误：{line}")


def generate(cubemx: Path, work: Path, cache: Path, recipe: dict) -> Path:
    """只调用外设代码生成，不安装包、不接受许可、不加载原来的 .mxproject。"""
    exe = cubemx / "STM32CubeMX.exe"
    java = cubemx / "jre/bin/java.exe"
    require(os.name == "nt" and java.is_file(), "请在 Windows 指定含自带 Java 的 CubeMX 安装目录")
    require(digest(exe.read_bytes()) == recipe["generator_sha256"], "CubeMX 可执行文件版本未获审定")
    for folder in (work, cache):
        require(folder != ROOT and ROOT not in folder.parents, "生成及缓存目录必须在仓库外")
        require(folder.as_posix().isascii() and '"' not in str(folder), "CubeMX 脚本请使用 ASCII 路径")
    work.mkdir(parents=True, exist_ok=False)
    marker = cache / ".mc02-generator-home"
    if not cache.exists():
        cache.mkdir(parents=True)
        marker.write_text(recipe["generator_sha256"], encoding="ascii")
    require(marker.is_file() and marker.read_text(encoding="ascii") == recipe["generator_sha256"],
            "不能复用个人目录或其他版本的缓存")
    # 首次启动也要提供空仓库，避免更新器弹出选择目录的对话框。
    (cache / "STM32Cube/Repository").mkdir(parents=True, exist_ok=True)
    raw, tmp = work / "raw", work / "tmp"
    raw.mkdir()
    tmp.mkdir()
    config = work / IOC
    config.write_bytes(text_bytes(PROJECT / IOC))
    require(digest(config.read_bytes()) == recipe["ioc_sha256"], "读取过程中工程输入发生变化")
    job = work / "commands.txt"
    job.write_bytes(f'config load "{config}"\r\ngenerate code "{raw}"\r\nexit\r\n'.encode("ascii"))
    env = dict(os.environ, TEMP=str(tmp), TMP=str(tmp), USERPROFILE=str(cache),
               LOCALAPPDATA=str(cache / "AppData/Local"), APPDATA=str(cache / "AppData/Roaming"))
    args = [str(java), "-Xmx1152m", f"-Duser.home={cache}", f"-Djava.io.tmpdir={tmp}",
            "-Dsun.java2d.d3d=false", "--add-exports=java.desktop/sun.awt=ALL-UNNAMED",
            "--add-opens=java.desktop/java.awt=ALL-UNNAMED", "-Dfile.encoding=UTF8", "-jar",
            "STM32CubeMX.exe", "-q", str(job)]
    (work / "argv.json").write_text(json.dumps(args, indent=2), encoding="utf-8")
    log = work / "generator.log"
    for attempt in range(2):
        try:
            with log.open("wb") as output:
                rc = subprocess.run(args, cwd=cubemx, env=env, stdout=output, stderr=subprocess.STDOUT,
                                    creationflags=subprocess.CREATE_NO_WINDOW, timeout=480).returncode
            break
        except subprocess.TimeoutExpired:
            # 新缓存的器件索引可能长时间占用更新器。仅在生成还没开始时复用缓存重试一次。
            detail = log.read_text(encoding="utf-8", errors="replace")
            (work / (log.stem + "-timeout.txt")).write_text("480s", encoding="ascii")
            if attempt or any(raw.iterdir()) or "generate code " in detail or "Updater busy" not in detail:
                raise
            log = work / "generator-retry.log"
            print("首次更新器超时，原始输出仍为空，复用专用缓存再试一次。", flush=True)
    (work / "exit.txt").write_text(str(rc), encoding="ascii")
    require(rc == 0, f"CubeMX 返回 {rc}，请检查 {log}")
    review_log(log.read_text(encoding="utf-8", errors="replace"))
    require(digest(text_bytes(config)) == recipe["ioc_sha256"], "CubeMX 改写了工程输入")
    return raw


def restore_only_missing(project: Path, result: Path, recipe: dict) -> int:
    """先验证全部文件，再排他创建缺失项。中断后下一次完整检查仍会报告缺失。"""
    validate_outputs(result, recipe)
    missing = validate_outputs(project, recipe, allow_missing=True)
    for name in missing:
        target = project / name
        require(project.resolve() in target.resolve().parents, f"目标超出外设工程：{name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("xb") as stream:
            stream.write((result / name).read_bytes())
    validate_outputs(project, recipe)
    return len(missing)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--regenerate", action="store_true", help="在全新目录实际生成；默认仅核对已有代码")
    parser.add_argument("--cubemx", type=Path, help="STM32CubeMX.exe 所在目录")
    parser.add_argument("--work-dir", type=Path, help="仓库外尚不存在的目录；保留原始代码、日志和审定输出")
    parser.add_argument("--cache", type=Path, help="仓库外专为本脚本创建的 CubeMX 缓存目录")
    parser.add_argument("--restore", action="store_true", help="生成通过后，只补齐缺失的已审定文件")
    parser.add_argument("--check-sdk", action="store_true", help="逐文件校验在库 SDK；实际生成时强制执行")
    args = parser.parse_args()
    if args.restore and not args.regenerate:
        parser.error("--restore 需要 --regenerate")
    try:
        recipe = read_recipe()
        check_startup()
        validate_outputs(PROJECT, recipe, args.restore)
        if args.check_sdk or args.regenerate:
            require(sdk_signature(PROJECT) == recipe["sdk"], "在库 SDK 文件集合或内容发生变化")
        if args.regenerate:
            if not args.cubemx or not args.work_dir:
                parser.error("--regenerate 需要 --cubemx 和 --work-dir")
            work = args.work_dir.resolve()
            cache = (args.cache or work.parent / "mc02-generator-cache").resolve()
            raw = generate(args.cubemx.resolve(), work, cache, recipe)
            result = work / "reviewed"
            apply_review(raw, result, recipe)
            require(recipe == read_recipe(), "生成期间审定输入改变")
            check_startup()
            if args.restore:
                print(f"恢复文件：{restore_only_missing(PROJECT, result, recipe)}")
            validate_outputs(PROJECT, recipe)
            shutil.copyfile(REVIEW / LOCK, work / LOCK)
            print(f"生成与逐项对照通过：{work}")
        print(f"MC-02：{len(recipe['generated'])} 个生成文件及启动约束通过")
        return 0
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        print(f"拒绝 MC-02 生成结果：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
