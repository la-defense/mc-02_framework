#!/usr/bin/env python3
"""用临时仓库核对裁判模拟器缺席和导入损坏的不同处理；不访问硬件。"""

import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]


class RefereeSimCheckoutGateTest(unittest.TestCase):
    """缺少可选仓库可以跳过，存在但不可导入必须报告失败。"""

    def run_isolated_check(self, checked_out):
        """复制集成测试到独立目录，避免本机已有模拟器影响结果。"""
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            tests_dir = root / "tests" / "tools"
            tests_dir.mkdir(parents=True)
            shutil.copyfile(ROOT / "tests/tools/test_referee_interaction_sim.py",
                            tests_dir / "test_referee_interaction_sim.py")
            if checked_out:
                (root / "tools/referee_sim").mkdir(parents=True)
            return subprocess.run(
                [sys.executable, "-I", "-m", "unittest", "discover", "-s", str(tests_dir)],
                cwd=root, capture_output=True, text=True, encoding="utf-8", errors="replace",
                timeout=30,
            )

    def test_absent_checkout_is_explicitly_skipped(self):
        result = self.run_isolated_check(False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("OK (skipped=1)", result.stderr)

    def test_existing_but_broken_checkout_is_an_error(self):
        result = self.run_isolated_check(True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("ModuleNotFoundError", result.stderr)
        self.assertIn("referee_sim_app", result.stderr)


if __name__ == "__main__":
    unittest.main()
