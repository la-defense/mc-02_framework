"""从 CAD 连杆交点独立算轮心，再比较 C 正解和模拟 16 位反馈链路；全程只处理内存数据。"""
import argparse
import cmath
import ctypes as ct
import json
import math
from pathlib import Path
import runpy
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from tools.wheel_leg import compare_kinematics as cross
from tools.wheel_leg import leg_kinematics as ref

EVIDENCE = ref.ZERO_FILE.parent
# 沿用之前验证过的轴心求交方法、接收报文构造和 C 结构体定义。
geometry = runpy.run_path(str(cross.CAD.with_name("verify.py")))
packet = runpy.run_path(str(EVIDENCE / "replay.py"))["packet"]
codec = runpy.run_path(str(EVIDENCE / "compare_c.py"))
Range, Feedback = codec["Range"], codec["Feedback"]


def linkage():
    """按原装配两个交点的朝向选解。轮心由 V、S、T 的位置恢复，不从杆角正解取得。"""
    parts = json.loads(cross.CAD.read_text(encoding="utf-8"))["parts"]
    points = {k: next(p["axes"][k]["YZ_mm"] for p in parts if k in p["axes"]) for k in "HKWUMVST"}

    def v(pair):
        return geometry["vector"](points, pair)

    circle = geometry["circle_joint"]
    first = math.copysign(1, (v("UV") / v("UM")).imag)
    second = math.copysign(1, (v("ST") / v("SK")).imag)
    turns = [cmath.rect(1, math.radians(-15 + 30*i/99)) for i in range(100)]
    for back in turns:
        m, k = v("HM") * back, v("HK") * back
        for front in turns:
            u = v("HU") * front
            joint_v = circle(u, m, abs(v("UV")), abs(v("MV")), first)
            s = m + (joint_v - m) / v("MV") * v("MS")  # V、M、S 在同一刚性件上。
            t = circle(s, k, abs(v("ST")), abs(v("KT")), second)
            wheel = k + (t - k) / v("KT") * v("KW")  # 由短臂 KT 恢复同一零件的 KW。
            yield math.atan2(k.real, -k.imag), math.atan2(u.real, -u.imag), wheel


def compare(model, protocol):
    """分别保留几何差和读数量化引入的差，避免把编码分辨率算作算法误差。"""
    decode = ct.CDLL(str(protocol.resolve())).DMProtocolDecodeFeedback
    decode.argtypes = [ct.POINTER(Range), ct.POINTER(ct.c_uint8), ct.c_uint8, ct.POINTER(Feedback)]
    decode.restype = ct.c_uint8
    table = json.loads(ref.ZERO_FILE.read_text(encoding="utf-8"))
    cross.require(table["status"] == "offline_estimates_only" and table["motor_output_authorized"] is False,
                  "本测试只读取四髋离线估计表")
    motors = table["channels"]
    profiles = codec["rx"].profiles()
    errors = dict(cad_vs_c_mm=0.0, quantized_vs_c_mm=0.0, quantized_vs_cad_mm=0.0, position_rad=0.0)

    def peak(key, value):
        cross.require(math.isfinite(value), f"{key} 非有限")
        errors[key] = max(errors[key], abs(value))

    def feedback(label, angle):
        motor = motors[label]
        tag = motor["id"]
        cross.require(tag == ref.LABELS[label], f"{label} 编号不一致")
        limits = Range(*profiles[tag][2])
        cross.require(limits.position_max == 12.5, "模拟位置范围与配置不符")
        p = motor["p0_rad"] + motor["sign"] * angle
        # 模拟报文前 7 字节为适配器包头、长度和标识。这里仅把 8 字节载荷交给生产解码器。
        data = (ct.c_uint8 * 8).from_buffer_copy(packet(tag, p)[7:15])
        result = Feedback()
        cross.require(decode(limits, data, 8, result) and result.motor_id == tag and result.state == 0,
                      f"{label} 模拟接收帧解码失败")
        peak("position_rad", result.position - p)
        return cross.Position(tag, motor["sign"], result.position, motor["p0_rad"])

    def wheel(q):
        pose = cross.Pose()
        cross.require(model.WheelLegForward(q, pose) == cross.OK, "CAD 网格上正解失败")
        return complex(pose.x_m, pose.z_m) * 1000  # 从 m 换成 CAD 用的 mm。

    n = 0
    for a, b, cad_mm in linkage():
        side = "L" if n % 2 == 0 else "R"
        ideal = wheel(cross.Angles(a, b))
        rear, front = feedback(side+"B", a), feedback(side+"F", b)
        q = cross.Angles()
        cross.require(model.WheelLegAnglesFromPositions(front, rear, q) == cross.OK, "反馈配对失败")
        actual = wheel(q)
        peak("cad_vs_c_mm", abs(cad_mm - ideal))
        peak("quantized_vs_c_mm", abs(actual - ideal))
        peak("quantized_vs_cad_mm", abs(actual - cad_mm))
        n += 1

    # 16 位最近码误差至多半步；另留 2 µrad 给单精度协议解码中的浮点舍入。
    budget = 12.5 / 65535 + 2e-6
    cross.require(n == 10000 and errors["cad_vs_c_mm"] < 0.001, f"CAD 对照失败：{errors}")
    cross.require(errors["position_rad"] <= budget and errors["quantized_vs_c_mm"] <= 460 * budget,
                  f"超过两段轴距乘角差的预算：{errors}")
    return dict(synthetic_cad_poses=n, synthetic_feedback_payloads=2*n, max_abs_difference=errors)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kinematics", type=Path)
    parser.add_argument("dm_protocol", type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(cross.host_library(args.kinematics), args.dm_protocol), indent=2, allow_nan=False))
