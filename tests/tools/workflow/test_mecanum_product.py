"""检查麦轮产品的预设、真实配置来源和厂商文件。临时反例不改动当前产品。"""

import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/workflow"))

import check_config_inputs
import check_product_layout
import presets


class MecanumProduct(unittest.TestCase):
    def test_pair_and_rejection(self):
        self.assertFalse(check_product_layout.check(ROOT, identity_only=True))
        self.assertEqual([p.name for p in presets.selected(None, mecanum=True)], ["c-observe", "c-vision"])
        with self.assertRaises(ValueError):
            presets.selected("bench-debug", mecanum=True)
        with tempfile.TemporaryDirectory() as tmp:
            # 预设名即使不变，观察版也绝不能被改成执行模式。
            file = Path(tmp) / "presets.json"
            product = ROOT / "vehicle/product.json"
            settings = json.loads((ROOT / "CMakePresets.json").read_text(encoding="utf-8"))
            for entry in settings["configurePresets"]:
                if entry["name"] == "c-observe":
                    entry["cacheVariables"]["C_PROFILE"] = "vision"
            file.write_text(json.dumps(settings), encoding="utf-8")
            self.assertTrue(presets.check_cmake(file, product))

    def test_mecanum_cannot_link_a_sentinel_fixture(self):
        source = ROOT / "vehicle/mecanum_robot/src/wire.c"
        deps = "mecanum/wire.o: #deps 1, deps mtime 1 (VALID)\n    " + str(ROOT / check_config_inputs.FIXTURE / "imu_mount.c")
        with self.assertRaisesRegex(ValueError, "哨兵配置"):
            check_config_inputs.mecanum_origins(ROOT, {"mecanum/wire.o": source}, deps, host=True)

    def test_vendor_hashes(self):
        base = ROOT / "third_party/mecanum"
        rows = (base / "SHA256SUMS").read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(rows), 33)
        for row in rows:
            expected, name = row.split("  ", 1)
            self.assertEqual(hashlib.sha256((base / name).read_bytes()).hexdigest(), expected, name)
