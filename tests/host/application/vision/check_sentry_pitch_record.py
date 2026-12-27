"""用主机上实际编译的 C 记录器喂给正式 Python 解码器。没有探针连接或控制收发。"""

from pathlib import Path
import struct
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/sentry_vision"))
import sentry_pitch_capture as capture


def check(recorder):
    """执行 CTest 指定的纯内存测试程序，核对 120 秒全量数据和环内最后的槽。"""
    with tempfile.TemporaryDirectory() as tmp:
        ring = Path(tmp) / "ring.bin"
        rows = Path(tmp) / "rows.bin"
        subprocess.run([recorder, ring, rows], check=True, timeout=10)
        tail = ring.read_bytes()
        stream = rows.read_bytes()
    n = 6001
    size = capture.SIZE
    capture.require(struct.unpack_from("<8I", tail) == (*capture.HEADER, n, 0, 0), "C 与 Python 记录头不一致")
    capture.require(len(tail) == 32 + size * capture.COUNT and len(stream) == n * size, "槽长度不一致")
    timeline = capture.Timeline(False)
    for i in range(n):
        raw = stream[i * size:(i + 1) * size]
        if i >= n - capture.COUNT:
            index = 32 + (i % capture.COUNT) * size  # 按序号找物理槽，跨环尾时不是线性位置。
            capture.require(raw == tail[index:index + size], "环内槽与逐行输出不一致")
        d = capture.decode(list(struct.unpack(f"<{capture.WORDS}I", raw)), i + 1)
        capture.require(d["tick"] == 100 + 20 * i and d["cycle"] == 1 + 10 * i, "控制周期或时间字段错位")
        capture.require(d["angle_deg"] == -2.5 and d["rate_dps"] == 0.25 and d["torque_ref"] is None,
                        "失能样本的姿态、角速度或空值约定错误")
        clock = i * 20_000_000  # 合成单调时标，只检验格式和统计，不替代实际 DAPLink。
        timeline.add(d, clock, clock, clock)
    capture.require(timeline.finish() == "idle_ok" and timeline.stats["rows"] == n, "失能窗口未通过")


if __name__ == "__main__":
    check(Path(sys.argv[1]).resolve(strict=True))
