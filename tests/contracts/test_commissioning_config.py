#!/usr/bin/env python3
"""检查受限观察固件的配置身份和运动入口拒绝规则。"""

import shutil
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


@unittest.skipUnless(all(shutil.which(tool) for tool in ("cmake", "ninja", "arm-none-eabi-gcc")),
                     "需要 CMake、Ninja 和 ARM GCC")
class CommissioningConfigTest(unittest.TestCase):
    """使用独立临时构建目录，不修改生产车型确认数据。"""

    def test_host_rejects_fixture_override(self):
        product = json.loads((ROOT / "vehicle/product.json").read_text(encoding="utf-8"))
        if not product["configured"]:
            # 未配置线的主机样本本来就只能来自 tests/fixtures。
            self.assertFalse((ROOT / "vehicle/sentinel_robot").exists())
            return
        with tempfile.TemporaryDirectory(prefix="mc02-no-fixture-") as temp:
            result = subprocess.run(["cmake", "-S", str(ROOT / "tests/host"), "-B", temp,
                                     "-DMC02_VEHICLE_CONFIG_SOURCE_DIR=tests/fixtures/sentinel_robot"],
                                    text=True, capture_output=True, timeout=30)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Vehicle config override is forbidden", result.stderr)

    def test_observation_and_rejections(self):
        configured = json.loads((ROOT / "vehicle/product.json").read_text(encoding="utf-8"))["configured"]
        if not configured:
            # main和待配置产品不能借旧车型参数生成观察或运动固件；实际执行配置验证拒绝原因。
            with tempfile.TemporaryDirectory(prefix="mc02-no-product-") as temp:
                for target in ("observe", "chassis", "gimbal", "integrated_vision"):
                    result = subprocess.run(["cmake", "-S", str(ROOT), "-B", str(Path(temp) / target),
                                             "-DMC02_PROFILE=commissioning", "-DMC02_VEHICLE=sentinel",
                                             f"-DMC02_COMMISSIONING_TARGET={target}"],
                                            capture_output=True, text=True, timeout=30)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("MC02 product is unconfigured", result.stdout + result.stderr)
                    self.assertFalse((Path(temp) / target / "generated/mc02_build_config.h").exists())
            return
        with tempfile.TemporaryDirectory(prefix="mc02-commissioning-") as temp:
            build = Path(temp) / "build"
            base = ["cmake", "--preset", "commission-observe-rcdiag-debug", "-B", str(build)]
            # 观察配置必须能生成，并把身份和禁止输出的选择写入生成头。
            result = subprocess.run(base, cwd=ROOT,
                                    capture_output=True, text=True, timeout=90)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            header = (build / "generated/mc02_build_config.h").read_text(encoding="utf-8")
            self.assertIn('#define MC02_BUILD_ROLE_NAME "commissioning"', header)
            for feature in ("COMMAND", "CHASSIS", "GIMBAL", "SHOOTER", "HEATER", "MOTOR_CONTROL", "LCD"):
                self.assertIn(f"#define MC02_FEATURE_{feature} 0", header)
            for rail in ("24V_1", "24V_2", "5V"):
                self.assertIn(f"#define MC02_POWER_{rail}_STAGE 0u", header)
            sources = (build / "mc02-selected-sources.txt").read_text(encoding="utf-8")
            self.assertIn("target=Basic_Framework_MC02_commissioning_observe_rcdiag.elf", sources)
            self.assertIn("application/diagnostics/bench/remote_bench.c", sources)  # 观察任务应实际进入构建清单。
            self.assertNotIn("application/chassis/chassis.c", sources)
            self.assertNotIn("application/gimbal/gimbal.c", sources)
            self.assertNotIn("application/shoot/shoot.c", sources)
            self.assertNotIn("framework/modules/motor/dji/dji_motor.c", sources)
            # 逐个检查运动请求和无效参数，不能沿用上一次成功的配置绕过拒绝。
            # 当前实车底盘已确认；负向确认检查在独立CMake规则中注入FALSE。
            chassis = subprocess.run(base + ["-DMC02_COMMISSIONING_TARGET=chassis", "-DMC02_BENCH_RC_DIAGNOSTICS=OFF"],
                                     cwd=ROOT, capture_output=True, text=True, timeout=90)
            self.assertEqual(chassis.returncode, 0, chassis.stdout + chassis.stderr)
            selected = (build / "generated/mc02_build_config.h").read_text(encoding="utf-8")
            self.assertIn("#define MC02_FEATURE_CHASSIS 1", selected)
            for feature in ("GIMBAL", "SHOOTER", "VISION"):
                self.assertIn(f"#define MC02_FEATURE_{feature} 0", selected)
            for options, reasons in (
                (["-DMC02_COMMISSIONING_TARGET=invalid"], ("Commissioning target is invalid",)),
                (["-DMC02_COMMISSIONING_TARGET=observe", "-DMC02_ENABLE_HEATER=ON"], ("IMU",)),
                (["-DMC02_COMMISSIONING_TARGET=observe", "-DMC02_ENABLE_HEATER=OFF",
                  "-DMC02_BOARD_ROLE=chassis"], ("single MC-02",)),
            ):
                with self.subTest(options=options):
                    result = subprocess.run(base + options, cwd=ROOT, capture_output=True,
                                            text=True, timeout=90)
                    self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
                    # 命令行尝试覆盖两项确认时，仍应完整报告车型源码里缺少的两项。
                    for reason in reasons:
                        self.assertIn(reason, result.stdout + result.stderr)


    def test_integrated_tracking_profile(self):
        """综合视觉跟踪版保留电机、底盘和云台，既不是裸板试算，也不能混入发射。"""
        product = json.loads((ROOT / "vehicle/product.json").read_text(encoding="utf-8"))
        if not product["configured"] or product["product"] != "sentinel":
            self.skipTest("仅哨兵活动配置生成综合视觉跟踪固件")
        with tempfile.TemporaryDirectory(prefix="mc02-integrated-tracking-") as temp:
            build = Path(temp)
            result = subprocess.run(
                ["cmake", "--preset", "commission-integrated-vision-rel", "-B", str(build),
                 "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"],
                cwd=ROOT, capture_output=True, text=True, timeout=90)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            header = (build / "generated/mc02_build_config.h").read_text(encoding="utf-8")
            self.assertIn('#define MC02_BUILD_ROLE_NAME "integrated_trk"', header)
            self.assertIn("#define MC02_FEATURE_SHOOTER 0", header)
            for feature in ("COMMAND", "REMOTE", "CHASSIS", "GIMBAL", "VISION", "MOTOR_CONTROL"):
                self.assertIn(f"#define MC02_FEATURE_{feature} 1", header)
            # 查实际编译命令，不以预设名或配置页的显示名称作为控制器已接入的证据。
            database = (build / "compile_commands.json").read_text(encoding="utf-8")
            compiled = {Path(entry["file"]).name for entry in json.loads(database)}
            expected = {"commissioning_integrated_cmd.c", "gimbal.c", "gimbal_pitch.c", "gimbal_smc.c",
                        "chassis.c", "master_process.c", "vision_control.c", "dmmotor.c", "dji_motor.c"}
            self.assertFalse(expected - compiled, expected - compiled)
            self.assertFalse({"commissioning_friction.c", "commissioning_loader.c", "shoot.c",
                              "vision_smc_observer.c", "vision_protocol_observer.c"} & compiled)
            self.assertNotIn("-DMC02_PROFILE_COMMISSIONING_SHOOTER", database)
            self.assertIn("-DMC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1", database)

    def test_unconfirmed_source_still_rejects_command_line_override(self):
        # 在隔离脚本中模拟未确认的车型源码；实际项目确认数据不改写。
        with tempfile.TemporaryDirectory(prefix="mc02-confirmation-rule-") as temp:
            script = Path(temp) / "check.cmake"
            script.write_text(f'''cmake_minimum_required(VERSION 3.22)
include("{(ROOT / "framework/build/mc02_vehicle_selection.cmake").as_posix()}")
set(MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED FALSE)
set(MC02_VEHICLE_MANUAL_INPUT_CONFIRMED FALSE)
mc02_require_commissioning_motion("${{MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED}}"
    "${{MC02_VEHICLE_MANUAL_INPUT_CONFIRMED}}")
''', encoding="utf-8")
            result = subprocess.run(["cmake", "-DMC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED=TRUE",
                "-DMC02_VEHICLE_MANUAL_INPUT_CONFIRMED=TRUE", "-P", str(script)],
                capture_output=True, text=True, timeout=20)
            self.assertNotEqual(result.returncode, 0)
            for text in ("Commissioning chassis requires confirmation", "MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED:",
                         "MC02_VEHICLE_MANUAL_INPUT_CONFIRMED:"):
                self.assertIn(text, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
