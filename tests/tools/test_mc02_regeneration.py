"""故意破坏外设生成结果，确认不会静默交付。测试无须安装生成器。"""
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/workflow"))
import regenerate_mc02 as gen


class CodeGenerationTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.tmp = Path(temp.name)
        self.recipe = gen.read_recipe()

    def test_reviewed_sources_and_startup(self):
        self.assertEqual(gen.validate_outputs(gen.PROJECT, self.recipe), [])
        gen.check_startup()
        # 不只看工程引脚，还要求最终 GPIO 初始化和 USB 序列号来源符合原产品。
        gpio = (gen.PROJECT / "Core/Src/gpio.c").read_text(encoding="utf-8")
        compact = "".join(gpio.split())
        for group in ("POWER_24V_2_Pin|POWER_24V_1_Pin|POWER_5V_Pin", "LCD_BLK_Pin|LCD_RES_Pin"):
            self.assertIn(group + ",GPIO_PIN_RESET);", compact)
            self.assertNotIn(group + ",GPIO_PIN_SET);", compact)
        desc = (gen.PROJECT / "USB_DEVICE/App/usbd_desc.h").read_text(encoding="utf-8")
        for i in (1, 2, 3):
            self.assertRegex(desc, rf"#define\s+DEVICE_ID{i}\s+\(UID_BASE")

    def test_missing_outputs_can_be_restored_but_local_changes_are_not_overwritten(self):
        target = self.tmp / "empty"
        restored = gen.restore_only_missing(target, gen.PROJECT, self.recipe)
        self.assertEqual(restored, 31)
        self.assertEqual(gen.restore_only_missing(target, gen.PROJECT, self.recipe), 0)
        gpio = target / "Core/Src/gpio.c"
        gpio.write_bytes(gpio.read_bytes().replace(b"POWER_5V_Pin, GPIO_PIN_RESET", b"POWER_5V_Pin, GPIO_PIN_SET"))
        self.assertIn(b"POWER_5V_Pin, GPIO_PIN_SET", gpio.read_bytes())
        before = gpio.read_bytes()
        with self.assertRaises(gen.Rejected):
            gen.restore_only_missing(target, gen.PROJECT, self.recipe)
        self.assertEqual(gpio.read_bytes(), before)

    def test_unknown_file_and_unknown_input_block_delivery(self):
        target = self.tmp / "copy"
        (target / "Core/Src").mkdir(parents=True)
        (target / "Core/Src/freertos.c").write_bytes(b"unexpected")
        with self.assertRaises(gen.Rejected):
            gen.validate_outputs(target, self.recipe, allow_missing=True)
        shutil.copyfile(gen.PROJECT / gen.IOC, target / gen.IOC)
        (target / gen.IOC).write_bytes((target / gen.IOC).read_bytes().replace(b"DB.6.0.170", b"unknown"))
        with self.assertRaises(gen.Rejected):
            gen.read_recipe(target)
        with self.assertRaises(gen.Rejected):
            gen.apply_review(target, self.tmp / "out", self.recipe)
        self.assertFalse((self.tmp / "out").exists())

    def test_scheduler_guards_are_not_just_hashes(self):
        source = gen.STARTUP / "scheduler.c"
        root = self.tmp / "startup"
        shutil.copytree(gen.STARTUP, root)
        for original, wrong in [
            ("osThreadStaticDef(", "osThreadDef("),
            ("MX_USB_DEVICE_Init();", "MX_USB_DEVICE_Init(); MX_USB_DEVICE_Init();"),
            ("RobotStartupRun()", "1u"),
        ]:
            with self.subTest(original=original):
                text = source.read_text(encoding="utf-8")
                (root / "scheduler.c").write_text(text.replace(original, wrong), encoding="utf-8")
                with self.assertRaises(gen.Rejected):
                    gen.check_startup(root)

    def test_success_code_alone_cannot_approve_an_unexpected_generator(self):
        log = ("New firmware version: STM32Cube FW_H7 V1.13.1 Old firmware version: null\n"
               "generate code temp\nCode succesfully generated under temp\nOK\n")
        gen.review_log(log)
        for bad in (log + "[ERROR] missing middleware\n", "OK\n", log.replace("1.13.1", "1.14.0")):
            with self.assertRaises(gen.Rejected):
                gen.review_log(bad)


if __name__ == "__main__":
    unittest.main()
