"""产品目录与固件清单检查回归，只使用临时文件和临时 Git 仓库，不连接硬件。"""

from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/workflow"))
import check_product_layout


class ProductLayoutTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory(prefix="mc02-product-layout-")
        self.root = Path(self.temporary.name)
        self.product = {
            "branch": "main", "kind": "framework", "configured": False,
            "schema_version": 2, "product": "framework", "role": "none", "board": None, "firmware_preset": None,
        }
        self.write_json("vehicle/product.json", self.product)

    def tearDown(self) -> None:
        self.temporary.cleanup()

    def write_json(self, name: str, data: dict) -> None:
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data), encoding="utf-8")

    def sentry(self) -> None:
        self.product.update(branch="sentry-vision", product="sentinel", board="mc02", kind="vehicle", configured=True,
                            role="single", firmware_preset="commission-integrated-vision-rel")
        self.write_json("vehicle/product.json", self.product)
        path = self.root / "vehicle/sentinel_robot"
        path.mkdir(parents=True, exist_ok=True)
        for name in check_product_layout.SENTINEL_FILES:
            (path / name).write_text("test configuration\n", encoding="utf-8")

    def manifest(self) -> dict:
        payload = b"firmware test bytes\n"
        path = self.root / "firmware/latest"
        path.mkdir(parents=True, exist_ok=True)
        (path / "firmware.bin").write_bytes(payload)
        data = {
            "source_commit": "a" * 40, "preset": self.product["firmware_preset"],
            "build_id": "1234567890abcdef" * 2,
            "artifacts": {"firmware.bin": {"size": len(payload),
                                          "sha256": hashlib.sha256(payload).hexdigest()}},
        }
        self.write_json("firmware/latest/manifest.json", data)
        return data

    def errors(self) -> list[str]:
        return check_product_layout.check(self.root, skip_git=True)

    def test_unconfigured_main_passes_with_extra_fields(self) -> None:
        self.product.update(description="主线，未配置")
        self.write_json("vehicle/product.json", self.product)
        self.assertEqual(self.errors(), [])

    def test_main_rejects_active_sentry_directory(self) -> None:
        (self.root / "vehicle/sentinel_robot").mkdir(parents=True)
        self.assertTrue(any("活动目录" in e for e in self.errors()))

    def test_main_cannot_be_configured(self) -> None:
        self.product.update(configured=True, firmware_preset="bench-rel")
        self.write_json("vehicle/product.json", self.product)
        self.assertTrue(any("configured=false" in e for e in self.errors()))

    def test_unconfigured_infantry_has_no_firmware(self) -> None:
        for branch, role in (("infantry-gimbal", "gimbal"), ("infantry-chassis", "chassis")):
            with self.subTest(branch=branch):
                self.product.update(branch=branch, kind="vehicle", role=role, product="infantry",
                                    board="rm-c" if role == "gimbal" else None)
                self.write_json("vehicle/product.json", self.product)
                self.assertEqual(self.errors(), [])
        self.manifest()
        self.assertTrue(any("未配置产品不得" in e for e in self.errors()))

    def test_product_fields_are_required_and_typed(self) -> None:
        for key, value in (("branch", "feature/test"), ("kind", "vehicle"),
                           ("role", "single"), ("configured", 0), ("board_role", "none"),
                           ("schema_version", 2.0), ("board", "mc02"), ("product", "infantry"),
                           ("firmware_preset", "bench-rel")):
            with self.subTest(key=key):
                changed = dict(self.product, **{key: value})
                self.write_json("vehicle/product.json", changed)
                self.assertTrue(self.errors())

    def test_configured_sentry_requires_configuration(self) -> None:
        self.sentry()
        path = self.root / "vehicle/sentinel_robot/sentinel_config.c"
        path.unlink()
        self.assertTrue(any("sentinel_config.c" in e for e in self.errors()))

    def test_board_is_not_inferred_from_role(self) -> None:
        self.sentry()
        for key, value in (("board", "rm-c"), ("product", "infantry"), ("branch", "sentry"),
                           ("role", "chassis"), ("configured", False)):
            with self.subTest(key=key):
                self.write_json("vehicle/product.json", {**self.product, key: value})
                self.assertTrue(self.errors())

    def test_reject_two_product_files(self) -> None:
        self.write_json("repository/product.json", self.product)
        self.assertTrue(any("旧产品声明" in e for e in self.errors()))

    def test_sentry_may_develop_without_firmware(self) -> None:
        self.sentry()
        self.assertEqual(self.errors(), [])

    def test_correct_firmware_hash_and_size_pass(self) -> None:
        self.sentry()
        self.manifest()
        self.assertEqual(self.errors(), [])

    def test_wrong_hash_and_size_are_reported(self) -> None:
        self.sentry()
        data = self.manifest()
        data["artifacts"]["firmware.bin"].update(sha256="0" * 64, size=999)
        self.write_json("firmware/latest/manifest.json", data)
        errors = self.errors()
        self.assertTrue(any("SHA-256 不符" in e for e in errors))
        self.assertTrue(any("大小不符" in e for e in errors))

    def test_manifest_identity_must_match_product(self) -> None:
        self.sentry()
        data = self.manifest()
        data.update(source_commit="--help", build_id="", preset="wrong-preset")
        self.write_json("firmware/latest/manifest.json", data)
        errors = self.errors()
        for field in ("source_commit", "build_id", "preset"):
            self.assertTrue(any(field in e for e in errors))

    def test_missing_file_and_empty_artifacts_fail(self) -> None:
        self.sentry()
        data = self.manifest()
        (self.root / "firmware/latest/firmware.bin").unlink()
        self.assertTrue(any("文件不存在" in e for e in self.errors()))
        data["artifacts"] = {}
        self.write_json("firmware/latest/manifest.json", data)
        self.assertTrue(any("非空文件字典" in e for e in self.errors()))

    def test_artifact_paths_cannot_traverse_or_use_drive_names(self) -> None:
        self.sentry()
        data = self.manifest()
        metadata = data["artifacts"]["firmware.bin"]
        for name in ("../escape.bin", "..\\escape.bin", "/escape.bin", "C:\\escape.bin",
                     "nested/file.bin", "file.bin:stream", ".", ".."):
            with self.subTest(name=name):
                data["artifacts"] = {name: metadata}
                self.write_json("firmware/latest/manifest.json", data)
                self.assertTrue(any("不能含路径" in e for e in self.errors()))

    def test_artifact_symlink_cannot_escape_latest_directory(self) -> None:
        self.sentry()
        self.manifest()
        path = self.root / "firmware/latest/firmware.bin"
        outside = self.root / "outside.bin"
        outside.write_bytes(path.read_bytes())
        path.unlink()
        try:
            path.symlink_to(outside)
        except OSError as exc:
            self.skipTest(f"此系统不允许创建测试符号链接：{exc}")
        self.assertTrue(any("链接指向目录外" in e for e in self.errors()))

    @unittest.skipUnless(shutil.which("git"), "未安装 Git")
    def test_source_commit_must_be_ancestor_and_detached_head_works(self) -> None:
        self.sentry()
        data = self.manifest()

        def git(*args: str) -> str:
            return subprocess.run(
                ["git", "-C", str(self.root), "-c", "user.name=Layout Test",
                 "-c", "user.email=layout@example.invalid", *args],
                capture_output=True, text=True, check=True,
            ).stdout.strip()

        git("init", "--quiet")
        git("add", "vehicle/product.json")
        git("commit", "--quiet", "-m", "first")
        first = git("rev-parse", "HEAD")
        git("commit", "--quiet", "--allow-empty", "-m", "second")
        second = git("rev-parse", "HEAD")
        data["source_commit"] = first
        self.write_json("firmware/latest/manifest.json", data)
        self.assertEqual(check_product_layout.check(self.root), [])
        git("checkout", "--quiet", "--detach", first)
        self.assertEqual(check_product_layout.check(self.root), [])
        data["source_commit"] = second
        self.write_json("firmware/latest/manifest.json", data)
        self.assertTrue(any("不是当前 HEAD" in e for e in check_product_layout.check(self.root)))


if __name__ == "__main__":
    unittest.main()
