"""产品身份、真实源码选择和任务归属。使用临时样本，不需要烧录。"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/workflow"))

import branch_policy
import check_product_layout
import check_todo
import verify_product


class BranchChecks(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.product = self.root / "repository/product.json"
        self.product.parent.mkdir()
        self.todo = self.root / ".Doc/TODO.md"
        self.todo.parent.mkdir()

    def test_ids_keep_history_and_follow_owner(self):
        for branch, prefix in branch_policy.PREFIX.items():
            self.product.write_text(json.dumps({"branch": branch}))
            for ident in ("MC02-0178", "FW-0012", prefix + "-0001", "IC-0000",
                          "MC02-9999", prefix + "-1", "XX-0001", "SN-0002"):
                self.todo.write_text(f"- [x] **{ident}** [bug] 测试样本。")
                report = check_todo.parse(self.todo)
                check_todo.check_ownership(report, self.todo)
                valid = ident in {"MC02-0178", "FW-0012", prefix + "-0001"} or (
                    prefix == "SN" and ident == "SN-0002")
                self.assertEqual(not report.errors, valid, (ident, branch))

    def test_old_identifier_is_only_vision(self):
        self.assertEqual(branch_policy.canonical("sentry"), "sentry-vision")
        self.assertEqual(branch_policy.canonical("sentry-导航分支"), "sentry-导航分支")
        self.product.write_text(json.dumps({"branch": "sentry", "kind": "vehicle",
            "board_role": "single", "configured": True, "firmware_preset": "commission-navigation-rel"}))
        self.assertTrue(any("预设" in s for s in check_product_layout.check(self.root, skip_git=True)))

    def test_active_source_selection(self):
        vision, navigation = branch_policy.TARGETS.values()
        data = self.root / "compile_commands.json"
        config = "application/config/sentinel_robot/sentinel_config.c"
        def sources(*files):
            data.write_text(json.dumps([{"file": f, "directory": str(self.root)} for f in files]))
        sources(vision.command, config)
        verify_product.check_sources(self.root, self.root, vision)
        for invalid in ((navigation.command, config), (vision.command,),
                        (vision.command, navigation.command, config),
                        (vision.command, config, "tests/fixtures/sentinel_robot/sentinel_config.c")):
            sources(*invalid)
            with self.assertRaises(ValueError):
                verify_product.check_sources(self.root, self.root, vision)
