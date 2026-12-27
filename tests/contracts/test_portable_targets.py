"""跨板检查不能把两个 v7E-M 目标、主机替身或另一块板的头混为一谈。"""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests/portable"))

import check_targets as target


class PortableTargetChecks(unittest.TestCase):
    def test_architecture_alone_is_not_enough(self):
        profile = """  Type: REL (Relocatable file)
  Machine: ARM
  Tag_CPU_arch: v7E-M
  Tag_THUMB_ISA_use: Thumb-2
  Tag_ABI_VFP_args: VFP registers
  Tag_FP_arch: VFPv4-D16
"""
        target.check_object("rm-c", profile)
        with self.assertRaisesRegex(ValueError, "Tag_FP_arch"):
            target.check_object("mc02", profile)
        with self.assertRaisesRegex(ValueError, "Tag_ABI_VFP_args"):
            target.check_object("rm-c", profile.replace("VFP registers", "Base AAPCS"))
        with self.assertRaisesRegex(ValueError, "Type"):
            target.check_object("rm-c", profile.replace("REL ", "EXEC "))

    def test_targets_are_not_synonyms(self):
        self.assertIn("-mcpu=cortex-m4", target.target_flags("rm-c"))
        self.assertIn("-mcpu=cortex-m7", target.target_flags("mc02"))
        self.assertNotIn("-DSTM32H723xx", target.target_flags("rm-c"))

    def test_transitive_dependencies_cannot_bypass_public_includes(self):
        source = "framework/modules/communication/can/can_topic_link.c"
        header = "framework/platform/api/platform_sync.h"
        with tempfile.TemporaryDirectory() as folder:
            dep = Path(folder) / "unit.d"
            dep.write_text(f"unit: {source} {header}\n", encoding="utf-8")
            self.assertEqual(target.dependencies(dep, source, []), [header])
            for invalid in ("framework/platform/api/../mc02/cubemx/Core/Inc/main.h",
                            "tests/fixtures/sentinel_robot/sentinel_config.h",
                            "framework/platform/mc02/bsp/bindings/board_can_stm32.h"):
                with self.subTest(header=invalid):
                    dep.write_text(f"unit: {source} {header} \\\n  {invalid}\n", encoding="utf-8")
                    with self.assertRaisesRegex(ValueError, "禁止跨板"):
                        target.dependencies(dep, source, [])


if __name__ == "__main__":
    unittest.main()
