"""固定仓库入口、板型边界和 VS Code 默认行为；不调用任何设备命令。"""
from pathlib import Path
import json
import re
import unittest

ROOT = Path(__file__).resolve().parents[2]


def data(name):
    return json.loads((ROOT / name).read_text(encoding="utf-8"))


class ProjectLayoutTests(unittest.TestCase):
    def test_one_mc02_project_and_no_old_roots(self):
        """路径搬迁之后，误复制回来的旧 CubeMX 工程也必须被发现。"""
        for name in ("Core", "Drivers", "USB_DEVICE", "Middlewares", ".mxproject",
                     "bsp", "modules", "cmake", "repository/product.json"):
            with self.subTest(path=name):
                self.assertFalse((ROOT / name).exists(), name)
        for pattern in ("*.ioc", "*.ld", "startup_stm32*.s", "openocd*.cfg", "*.svd"):
            self.assertEqual(list(ROOT.glob(pattern)), [])
        board = ROOT / "framework/platform/mc02"
        self.assertEqual(list(board.rglob("*.ioc")), [board / "cubemx/Basic_Framework_MC02.ioc"])
        for name in ("cubemx/Core", "cubemx/USB_DEVICE", "cubemx/Drivers", "cubemx/Middlewares",
                     "startup/board_entry.c", "startup/scheduler.c", "linker/STM32H723VGTx_FLASH.ld"):
            self.assertTrue((board / name).exists(), name)
        self.assertEqual(data("framework/platform/rm-c/target.json")["part"], "STM32F407IG")

    def test_public_api_does_not_import_peripheral_or_kernel_headers(self):
        """公开层不得靠相对路径绕开目标编译时的 include 白名单。"""
        root = ROOT / "framework/platform/api"
        headers = list(root.rglob("*.h"))
        self.assertTrue(headers)
        for header in headers:
            includes = re.findall(r'^\s*#\s*include\s*["<]([^">]+)', header.read_text(encoding="utf-8"), re.M)
            for item in includes:
                with self.subTest(header=header.name, include=item):
                    self.assertNotRegex(item.lower(), r"(stm32|cmsis|freertos|^main\.h$|_hal|[/\\])")

    def test_test_packages_are_discoverable(self):
        """unittest 只自动下探包目录，移动文件时不能静默丢掉一组测试。"""
        for name in ("contracts", "tools"):
            for case in (ROOT / "tests" / name).rglob("test_*.py"):
                folder = case.parent
                while folder != ROOT:
                    self.assertTrue((folder / "__init__.py").is_file(), str(case))
                    folder = folder.parent

    def test_vscode_build_cannot_trigger_download(self):
        product = data("vehicle/product.json")
        tasks = data(".vscode/tasks.json")["tasks"]
        configs = data(".vscode/launch.json")["configurations"]
        labels = {task["label"] for task in tasks}
        self.assertEqual(len(labels), len(tasks))
        defaults = [task for task in tasks if task.get("group", {}).get("isDefault")]
        self.assertEqual(len(defaults), 1)
        default = defaults[0]
        self.assertEqual(default["command"], "wsl.exe")
        self.assertNotIn("dependsOn", default)
        prefix = ["--cd", "${workspaceFolder}", "--exec", "python3"]
        expected = (["tools/workflow/verify_product.py"] if product["configured"]
                    else ["tools/workflow/verify.py", "--host"])
        self.assertEqual(default["args"], prefix + expected + ["--parallel", "3"])
        self.assertTrue(any(t.get("args") == prefix + ["tests/portable/check_targets.py"] for t in tasks))
        if not product["configured"]:
            self.assertEqual(len(tasks), 2)
            self.assertEqual(configs, [])
            return
        if product["product"] == "mecanum":
            # 本车没有 H723 启动预设，也不能借用它的下载任务。
            self.assertEqual(configs, [])
            for task in tasks:
                self.assertIn(task["args"][4], {"tools/workflow/verify.py", "tools/workflow/verify_product.py",
                                                "tests/portable/check_targets.py"})
        else:
            self.assertTrue(configs)
        for task in tasks:
            needs = task.get("dependsOn", [])
            for dependency in ([needs] if isinstance(needs, str) else needs):
                self.assertIn(dependency, labels)
            for arg in task.get("args", []):
                if arg.endswith((".cfg", ".py")):
                    self.assertTrue((ROOT / arg.removeprefix("${workspaceFolder}/")).is_file(), arg)
        for config in configs:
            self.assertIn("台架", config["name"])
            self.assertIn("/bench-debug/", config["executable"])
            if "preLaunchTask" in config:
                self.assertIn(config["preLaunchTask"], labels)
            for item in [config["svdFile"], *config.get("configFiles", [])]:
                self.assertTrue((ROOT / item.removeprefix("${workspaceFolder}/")).is_file(), item)


if __name__ == "__main__":
    unittest.main()
