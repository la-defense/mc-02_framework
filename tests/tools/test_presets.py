"""官方预设清单、产物命名和 CMake 漂移检查的回归。

测试只使用临时 JSON，不运行 CMake，也不修改仓库预设。
作者：MC-02 contributors；许可：BSD-3-Clause，详见仓库 LICENSE。
"""

from __future__ import annotations

import json
import io
import sys
import tempfile
import unittest
from pathlib import Path
from contextlib import redirect_stdout
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "workflow"))

import presets


class PresetTests(unittest.TestCase):
    def test_official_artifact_names(self) -> None:
        lookup = {preset.name: preset for preset in presets.OFFICIAL}
        self.assertEqual(
            presets.artifact_name(lookup["bench-debug"]),
            "Basic_Framework_MC02_bench_safe.elf",
        )
        self.assertEqual(
            presets.artifact_name(lookup["rcdiag-debug"]),
            "Basic_Framework_MC02_rcdiag_bench_safe.elf",
        )
        self.assertEqual(
            presets.artifact_name(lookup["robot-chassis-debug"]),
            "Basic_Framework_MC02_chassis_robot.elf",
        )
        self.assertEqual(
            presets.artifact_name(lookup["robot-gimbal-rel"]),
            "Basic_Framework_MC02_gimbal_robot.elf",
        )
        self.assertEqual(
            presets.artifact_name(lookup["identdiag-debug"]),
            "Basic_Framework_MC02_ident_bench_safe.elf",  # 只读识别固件有独立产物名。
        )

    def test_profile_arguments_flag_rc_diagnostics(self) -> None:
        lookup = {preset.name: preset for preset in presets.OFFICIAL}
        arguments = presets.profile_arguments(
            lookup["rcdiag-debug"], Path("build"), Path("firmware.elf")
        )
        self.assertIn("--rc-diagnostics", arguments)
        plain = presets.profile_arguments(
            lookup["bench-debug"], Path("build"), Path("firmware.elf")
        )
        self.assertNotIn("--rc-diagnostics", plain)

    def test_default_builds_exclude_unconfirmed_robot(self) -> None:
        matrix = presets.github_matrix(configured=True)
        self.assertEqual(len(matrix), 5)  # 裸板基线四种预设加只读电机识别。
        self.assertEqual(presets.selected(None), list(presets.BUILDABLE))
        for row in matrix:
            self.assertTrue(row["artifact"].endswith(".elf"))
            self.assertEqual(row["profile"], "bench_safe")

    def test_smc_observer_is_opt_in_and_receive_only(self) -> None:
        """只在点名时验证这个裸板产物，并拒绝误继承成普通协议观察版。"""
        name = "smc-observer-rel"
        (preset,) = presets.selected(name)
        self.assertEqual(presets.artifact_name(preset), "Basic_Framework_MC02_smc_observer_bench_safe.elf")
        self.assertNotIn(preset, presets.selected(None))
        self.assertNotIn(name, {p["name"] for p in presets.github_matrix(configured=True)})
        data = json.loads((ROOT / "CMakePresets.json").read_text(encoding="utf-8"))
        entry = next(p for p in data["configurePresets"] if p["name"] == name)
        entry["cacheVariables"]["MC02_BENCH_SMC_OBSERVER"] = "OFF"
        with tempfile.TemporaryDirectory(prefix="smc-preset-") as directory:
            path = Path(directory) / "CMakePresets.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            self.assertTrue(any("MC02_BENCH_SMC_OBSERVER" in msg for msg in presets.check_cmake(path)))

    def test_commissioning_observation_is_opt_in(self) -> None:
        name = "commission-observe-rcdiag-debug"
        (preset,) = presets.selected(name)
        filename = presets.artifact_name(preset)
        self.assertEqual(filename, "Basic_Framework_MC02_commissioning_observe_rcdiag.elf")
        check_args = presets.profile_arguments(preset, Path("build"), Path(filename))
        self.assertEqual(check_args, [filename, "--profile", "commissioning", "--role", "single",
                                     "--build-dir", "build", "--commissioning-target", "observe", "--rc-diagnostics"])
        self.assertNotIn(preset, presets.selected(None))  # 本地默认验证沿用原基线。
        self.assertNotIn(name, {row["name"] for row in presets.github_matrix(configured=True)})  # CI 也保留原矩阵。

    def test_list_does_not_offer_firmware_for_unconfigured_product(self) -> None:
        output = io.StringIO()
        with patch.object(presets, "product_is_configured", return_value=False), redirect_stdout(output):
            self.assertEqual(presets.main(["--list"]), 0)
        self.assertIn("未配置", output.getvalue())
        self.assertNotIn("bench-debug", output.getvalue())

    def test_repository_cmake_matches_official_list(self) -> None:
        self.assertEqual(presets.check_cmake(), [])

    def test_unconfigured_product_has_no_firmware_matrix(self) -> None:
        self.assertEqual(presets.github_matrix(configured=False), [])

    def test_unconfigured_product_rejects_firmware_presets(self) -> None:
        with tempfile.TemporaryDirectory(prefix="mc02-unconfigured-") as directory:
            root = Path(directory)
            product = root / "product.json"
            product.write_text(json.dumps({"configured": False}), encoding="utf-8")
            path = root / "CMakePresets.json"
            path.write_text(json.dumps({"configurePresets": [{"name": "framework-unconfigured"}]}), encoding="utf-8")
            self.assertEqual(presets.check_cmake(path, product), [])
            path.write_text(json.dumps({"configurePresets": [{"name": "bench-debug"}]}), encoding="utf-8")
            self.assertTrue(presets.check_cmake(path, product))

    def test_cmake_drift_is_reported(self) -> None:
        # 构造完整固件清单，main删除活动固件预设后仍验证真实漂移检测。
        data = {"configurePresets": [], "buildPresets": []}
        for preset in presets.OFFICIAL:
            values = {"MC02_PROFILE": preset.profile, "MC02_BOARD_ROLE": preset.role,
                      "CMAKE_BUILD_TYPE": preset.build_type}
            if preset.profile == "commissioning":
                values.update(MC02_COMMISSIONING_TARGET="observe", MC02_BENCH_RC_DIAGNOSTICS="ON",
                              MC02_ENABLE_HEATER="OFF", MC02_ENABLE_LCD="OFF")
            data["configurePresets"].append({"name": preset.name, "cacheVariables": values})
            data["buildPresets"].append({"name": preset.name, "configurePreset": preset.name})
        for entry in data["configurePresets"]:
            if entry["name"] == "robot-chassis-debug":
                entry["cacheVariables"]["MC02_BOARD_ROLE"] = "gimbal"
        with tempfile.TemporaryDirectory(prefix="mc02-presets-") as directory:
            path = Path(directory) / "CMakePresets.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            errors = presets.check_cmake(path)
        self.assertTrue(any("MC02_BOARD_ROLE" in error for error in errors))


if __name__ == "__main__":
    unittest.main()
