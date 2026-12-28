"""用真实 C 记录器生成跨毫秒回绕的数据，确认离线工具能拒绝错板、半写、缺拍和伪造的有效窗。"""

import struct
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/sentry_vision"))
import sentry_motion_summary as motion


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def rejected(call, reason):
    try:
        call()
    except ValueError as exc:
        require(reason in str(exc), f"意外失败：{exc}")
    else:
        raise RuntimeError(f"没有拒绝：{reason}")


def run(recorder, folder):
    sample = folder / "motion-1.bin"
    subprocess.run([recorder, str(sample)], timeout=15, check=True)
    data = sample.read_bytes()
    report = motion.decode(data)
    require(report["comparable"] and report["reason"] == "release", "正常释放没有保留")
    require(report["session_samples"] == 4301 and report["kept_samples"] == 3801, "覆盖计数")
    require([row["window"] for row in report["rows"]] == list(range(2, 18)), "环形顺序")
    require(report["rows"][0]["start_ms"] == 100 and report["rows"][-1]["count"] == 51, "回绕时刻或尾窗")
    metrics = report["metrics"]
    require(metrics["yaw_rms_deg"] == 2 and metrics["pitch_rms_deg"] == 1, "按样本数求 RMS")
    require(metrics["big_sat_pct"] == 100 and metrics["mini_sat_pct"] == 0 and
            metrics["pitch_sat_pct"] == 100 and metrics["mini_peak_deg"] == 7, "饱和与行程")
    require(metrics["wheel_v_rms_m_s"] == .5 and metrics["wheel_wz_rms_rad_s"] == 1, "工况")
    require(metrics["split_imu"] == 1901, "两次读取的 IMU 序号")
    # 以下只为文件级交叉核对构造身份替身，不生成板端记录。
    info = {"expected": list(range(12)), "build_id": "0" * 40, "sha256": "1" * 64}
    identity = struct.pack("<12I", *info["expected"])
    for name in ("before", "after"):
        (folder / f"identity-{name}.bin").write_bytes(identity)
    (folder / "motion-2.bin").write_bytes(data)
    require(motion.read_pair(info, folder)["session"] == 1, "双读")
    (folder / "identity-after.bin").write_bytes(identity[:-1] + b"\xff")
    rejected(lambda: motion.read_pair(info, folder), "身份")
    (folder / "identity-after.bin").write_bytes(identity)
    (folder / "motion-2.bin").write_bytes(data[:-1] + b"\xff")
    rejected(lambda: motion.read_pair(info, folder), "两次")
    rejected(lambda: motion.decode(data[:-4]), "长度")
    rejected(lambda: motion.decode(bytes(4) + data[4:]), "冻结")
    rejected(lambda: motion.decode(data[:-1] + b"\xff"), "校验")

    def change(fmt, offset, value):
        modified = bytearray(data)
        struct.pack_into(fmt, modified, offset, value)
        struct.pack_into("<I", modified, 60, motion.checksum(modified))
        return motion.decode(bytes(modified))

    base = 64 + 2 * 80
    rejected(lambda: change("<H", base + 8, 0), "拍数")
    rejected(lambda: change("<H", base + 12, 251), "计数")
    rejected(lambda: change("<f", base + 24, float("nan")), "数值")
    rejected(lambda: change("<I", base, 0), "时刻")
    rejected(lambda: change("<I", 40, 200), "样本")
    for code in (2, 3, 4):
        require(not change("<I", 44, code)["comparable"], "非正常结束不可对比")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        run(sys.argv[1], Path(work))
