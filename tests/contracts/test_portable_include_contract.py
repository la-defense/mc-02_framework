"""验证可移植框架目标不会通过编译选项继承厂商或 RTOS 头路径。"""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/workflow"))
from check_firmware_profile import (  # noqa: E402
    check_portable_dependencies, check_portable_includes, find_link_command, expand_link_response,
    check_attitude_dependencies, check_attitude_includes, source_target,
)
from check_selected_headers import display_header, is_selected_header  # noqa: E402


class PortableIncludeContractTest(unittest.TestCase):
    """以真实工作区路径检查允许与拒绝的编译选项。"""

    def entry(self, *arguments):
        """构造编译数据库项，不运行编译器或改写工作区。"""
        return {"directory": str(ROOT), "arguments": ["cc", *arguments]}

    def test_external_build_generated_header_is_checked(self):
        # 模拟仓库外构建目录，生成配置头仍须进入独立编译检查。
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory).resolve()
            root, build = base / "source", base / "outside-build"
            generated = build / "generated" / "mc02_build_config.h"
            source = root / "application" / "robot.h"
            internal_build = build / "CMakeFiles" / "private.h"
            self.assertTrue(is_selected_header(generated, root, build))
            self.assertTrue(is_selected_header(source, root, build))
            self.assertFalse(is_selected_header(internal_build, root, build))
            self.assertEqual(display_header(generated, root, build),
                             "<build>/generated/mc02_build_config.h")

    def test_framework_paths_are_accepted(self):
        # 分离和拼接两种写法都应识别为已允许的框架目录。
        entry = self.entry("-Iframework/runtime/monitoring", "-I", "framework/platform/api", "-isystem", "framework/runtime/log")
        check_portable_includes(entry, ROOT, "framework/runtime/monitoring/daemon.c")
        # 安全模块的公开状态定义也可进入框架目标。
        check_portable_includes(self.entry("-Iframework/runtime/safety", "-Iframework/platform/api", "-Iframework/runtime/log"),
                                ROOT, "framework/runtime/safety/robot_safety.c")
        # 板间链路可访问逻辑 CAN、时间映射和 CRC 的接口目录。
        check_portable_includes(self.entry("-Iframework/platform/api", "-Iframework/modules/communication/can",
                                           "-Iframework/modules/communication/time_sync", "-Iframework/modules/algorithm"),
                                ROOT, "framework/modules/communication/can/can_topic_link.c")
        # DJI 控制只能访问自有电机接口与公共单位定义。
        check_portable_includes(self.entry("-Iframework/contracts", "-Iframework/modules/motor", "-Iframework/platform/api"),
                                ROOT, "framework/modules/motor/dji/dji_motor.c")
        check_portable_includes(self.entry("-Iframework/runtime/monitoring", "-Iframework/platform/api"),
                                ROOT, "framework/runtime/monitoring/runtime_stats.c")  # 统计使用可移植接口。

    def test_vendor_and_rtos_paths_are_rejected(self):
        # 同时覆盖拼接、分离和系统头参数，防止替换选项形式后漏检。
        for flags in (("-Iframework/platform/mc02/cubemx/Drivers/CMSIS/Include",),
                      ("-I", "framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/include"),
                      ("-isystem", "framework/platform/mc02/cubemx/Core/Inc"),
                      ("-isystemCore/Inc",), ("-I",)):
            with self.subTest(flags=flags), self.assertRaises(SystemExit):
                check_portable_includes(self.entry(*flags), ROOT, "framework/runtime/monitoring/daemon.c")

    def test_forced_include_is_rejected(self):
        # 隐式强制包含也可能把厂商定义带入，应明确拒绝。
        with self.assertRaises(SystemExit):
            check_portable_includes(self.entry("-include", "framework/platform/mc02/cubemx/Core/Inc/main.h"), ROOT,
                                    "framework/runtime/monitoring/daemon.c")

    def test_actual_project_dependencies_are_checked(self):
        # 编译选项合规时仍须检查实际头文件，阻止相对路径绕过允许列表。
        source = "framework/runtime/monitoring/daemon.c"
        valid = f"object: #deps 2, deps mtime 1 (VALID)\n    {ROOT / source}\n    /usr/include/stdint.h\n"
        check_portable_dependencies(valid, ROOT, ROOT / "build", source)
        # 框架的逻辑资源编号可从板级目录单独引用，不能因此放行板级适配头。
        check_portable_dependencies(valid + f"    {ROOT / 'framework/platform/api/platform_resources.h'}\n",
                                    ROOT, ROOT / "build", source)
        check_portable_dependencies(valid + f"    {ROOT / 'framework/platform/api/platform_analog.h'}\n",
                                    ROOT, ROOT / "build", source)
        # 电机公开类型可以使用，但依赖链仍不放行外设实现头。
        check_portable_dependencies(valid + f"    {ROOT / 'framework/modules/motor/motor_def.h'}\n",
                                    ROOT, ROOT / "build", source)
        # 上位机 V2 只引用整车话题编号声明，不放行整个 application 目录。
        check_portable_dependencies(valid + f"    {ROOT / 'application/topics/robot_topics.h'}\n",
                                    ROOT, ROOT / "build", source)
        check_portable_dependencies(valid + f"    {ROOT / 'framework/runtime/can/robot_can_bridge_task.h'}\n",
                                    ROOT, ROOT / "build", source)  # 电机任务仅需桥接服务入口。
        # 整车配置现为框架公开接口；板级适配实现仍不属于公开头。
        check_portable_dependencies(valid + f"    {ROOT / 'application/topics/robot_messages.h'}\n",
                                    ROOT, ROOT / "build", source)
        # 任务创建只允许依赖模块选择和初始化诊断的公开声明。
        check_portable_dependencies(valid + f"    {ROOT / 'framework/runtime/composition/vehicle_selection.h'}\n"
                                    f"    {ROOT / 'framework/runtime/composition/module_plan.h'}\n"
                                    f"    {ROOT / 'framework/runtime/startup/init_diagnostic.h'}\n",
                                    ROOT, ROOT / "build", source)
        # 姿态任务可使用样本类型及短时探针声明，寄存器头仍不可带入。
        check_portable_dependencies(valid + f"    {ROOT / 'framework/modules/sensors/bmi088/bmi088_data.h'}\n"
                                    f"    {ROOT / 'framework/platform/api/platform_probe.h'}\n"
                                    f"    {ROOT / 'build/generated/mc02_build_config.h'}\n",
                                    ROOT, ROOT / "build", source)
        with self.assertRaises(SystemExit):
            check_portable_dependencies(valid + f"    {ROOT / 'framework/platform/mc02/bsp/dwt/bsp_dwt.h'}\n",
                                        ROOT, ROOT / "build", source)
        with self.assertRaises(SystemExit):
            check_portable_dependencies(valid + f"    {ROOT / 'framework/platform/mc02/bsp/bindings/board_uart_stm32.h'}\n",
                                        ROOT, ROOT / "build", source)
        with self.assertRaises(SystemExit):
            check_portable_dependencies(valid + f"    {ROOT / 'framework/platform/mc02/cubemx/Core/Inc/main.h'}\n",
                                        ROOT, ROOT / "build", source)
        # BMI088 私有寄存器头仅允许该驱动使用，不允许其他业务越过采样接口。
        sensor_private = f"    {ROOT / 'framework/modules/sensors/bmi088/bmi088_regNdef.h'}\n"
        with self.assertRaises(SystemExit):
            check_portable_dependencies(valid + sensor_private, ROOT, ROOT / "build", source)
        check_portable_dependencies(valid + sensor_private, ROOT, ROOT / "build", "framework/modules/sensors/bmi088/bmi088.c")
        # 可访问 CAN 框架目录也不允许间接引用芯片头。
        with self.assertRaises(SystemExit):
            check_portable_dependencies(valid + f"    {ROOT / 'framework/platform/mc02/cubemx/Drivers/CMSIS/Include/core_cm7.h'}\n",
                                        ROOT, ROOT / "build", source)
        with self.assertRaises(SystemExit):
            check_portable_dependencies("object: deps not found\n", ROOT, ROOT / "build", source)

    def test_link_check_uses_final_link_not_compile_command(self):
        # 只编译了某对象并不表示它进入最终固件，检查必须选中 ELF 链接行。
        commands = "cc -c module.c -o module.c.obj\ncc other.c.obj -o firmware.elf\n"
        link = find_link_command(commands, "firmware.elf")
        self.assertNotIn("module.c.obj", link)
        with self.assertRaises(SystemExit):
            find_link_command(commands, "missing.elf")

    def test_windows_link_response_is_required_and_bounded(self):
        # cmd.exe 的外层引号不能遮住 ELF 输出，响应文件必须提供实际对象。
        command = 'cmd.exe /C "cc @CMakeFiles\\firmware.rsp -o firmware.elf && echo done"'
        self.assertEqual(find_link_command(command, "firmware.elf"), command)
        with tempfile.TemporaryDirectory() as directory:
            build = Path(directory)
            with self.assertRaises(SystemExit):
                expand_link_response(command, build)  # 缺失响应文件不能视为通过。
            response = build / "CMakeFiles" / "firmware.rsp"
            response.parent.mkdir()
            response.write_text('CMakeFiles\\module.dir\\module.c.obj', encoding="utf-8")
            self.assertIn("CMakeFiles/module.dir/module.c.obj", expand_link_response(command, build))
            response.write_text('@other.rsp', encoding="utf-8")
            with self.assertRaises(SystemExit):
                expand_link_response(command, build)  # 防止未检查的嵌套文件隐藏输入。
            with self.assertRaises(SystemExit):
                expand_link_response('cc @../outside.rsp -o firmware.elf', build)

    def test_attitude_adapter_isolated_from_chip_headers(self):
        # 姿态适配器可使用框架算法和 Fusion，不可继承芯片目录或强制包含芯片头。
        source = "framework/modules/algorithm/attitude_filter.c"
        check_attitude_includes(self.entry("-Iframework/modules/algorithm", "-Iframework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion"),
                                ROOT, source)
        for flags in (("-Iframework/platform/mc02/cubemx/Core/Inc",), ("-include", "framework/platform/mc02/cubemx/Core/Inc/main.h")):
            with self.subTest(flags=flags), self.assertRaises(SystemExit):
                check_attitude_includes(self.entry(*flags), ROOT, source)
        valid = f"object: #deps 2, deps mtime 1 (VALID)\n    {ROOT / source}\n    {ROOT / 'framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.h'}\n"
        check_attitude_dependencies(valid, ROOT, ROOT / "build", source)
        with self.assertRaises(SystemExit):
            check_attitude_dependencies(valid + f"    {ROOT / 'framework/platform/mc02/cubemx/Core/Inc/main.h'}\n",
                                        ROOT, ROOT / "build", source)

    def test_source_target_follows_build_layers(self):
        # 验证已隔离源码、适配器、板级和第三方源码各自归属。
        portable = {"framework/runtime/monitoring/runtime_stats.c"}
        cases = {
            "framework/runtime/monitoring/runtime_stats.c": "mc02_portable_framework",
            "framework/modules/algorithm/attitude_filter.c": "mc02_attitude_adapter",
            "framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c": "mc02_fusion_backend",
            "framework/platform/mc02/cubemx/Core/Src/main.c": "mc02_board_backend",
            "framework/platform/mc02/bsp/can/platform_can_stm32.c": "mc02_board_backend",
            "framework/platform/mc02/bsp/adapters/vehicle_health_port_stm32.c": "mc02_board_backend",
            "framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c": "mc02_board_backend",
            "framework/platform/mc02/bsp/super_cap/super_cap.c": "mc02_board_backend",
            "framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c": "mc02_vendor_system",
        }
        for source, expected in cases.items():
            with self.subTest(source=source):
                self.assertEqual(source_target(source, portable, "firmware.elf"), expected)
        # 新业务若漏登记到框架目标，检查器不能允许它继承固件入口的厂商头路径。
        with self.assertRaises(SystemExit):
            source_target("framework/modules/example/unclassified.c", portable, "firmware.elf")


if __name__ == "__main__":
    unittest.main()
