"""把内存中的模拟位置、速度码交给生产 C 解码器，区分计算差和读数量化差。"""
import argparse
import ctypes as ct
import itertools
import json
import math
from pathlib import Path
import runpy
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from tools.wheel_leg import compare_leg_state as cross, hip_feedback as rx
from tools.wheel_leg import leg_kinematics as kin, leg_state as ref
from tools.wheel_leg.compare_kinematics import require, samples

codec = runpy.run_path(str(kin.ZERO_FILE.parent / "compare_c.py"))
Range, Feedback = codec["Range"], codec["Feedback"]


def compare(lib, protocol):
    decode = ct.CDLL(str(protocol.resolve())).DMProtocolDecodeFeedback
    decode.argtypes = [ct.POINTER(Range), ct.POINTER(ct.c_uint8), ct.c_uint8, ct.POINTER(Feedback)]
    decode.restype = ct.c_uint8
    table = rx.profiles()
    limits = Range(*table[1][2])
    require(limits.position_max == 12.5 and limits.velocity_max == 45, "请复核模拟码量程")
    channels = json.loads(kin.ZERO_FILE.read_text(encoding="utf-8"))["channels"]
    window = cross.Window(1000000, 100, 0)
    algorithm, quantized = {}, {}
    input_error = {"position_rad": 0.0, "velocity_rad_s": 0.0}

    def unpack(label, p, v, zero_code=None):
        channel = channels[label]
        tag = channel["id"]
        require(table[tag][0] == label and table[tag][2] == table[1][2], "编号或量程变化")
        pos = round((p + 12.5)*65535/25)
        speed = round((v + 45)*4095/90) if zero_code is None else zero_code
        # 构造接收载荷，状态为失能。12 位速度与力矩共用中间的一个字节。
        payload = bytes([tag]) + pos.to_bytes(2, "big") + ((speed << 12) | 2048).to_bytes(3, "big")
        payload += bytes([24, 25])
        reason, raw = rx.decode(rx.Frame(window.now_us, tag, "std_rx", 8, payload), table)
        require(reason == "candidate" and raw["motor_id"] == tag, "模拟帧不符合既有接收条件")
        data, decoded = (ct.c_uint8*8).from_buffer_copy(payload), Feedback()
        require(decode(limits, data, 8, decoded) and decoded.motor_id == tag and not decoded.state, "解码失败")
        require(abs(decoded.position-raw["p_rad"]) < 2e-6 and abs(decoded.velocity-raw["v_rad_s"]) < 5e-6,
                "位置或速度拆码不一致")
        position = cross.base.Position(tag, channel["sign"], decoded.position, channel["p0_rad"])
        return cross.Sample(position, decoded.velocity, window.now_us)

    def solve(rear, front):
        out = cross.State()
        require(lib.WheelLegStateFromFeedback(front, rear, window, out) == cross.OK, "量化后解算失败")
        # 将同一解码结果送给另一套解析式，暂时排除读数量化的影响。
        a, b = [s.position.sign*(s.position.position_rad-s.position.p0_rad) for s in (rear, front)]
        u, v = [s.position.sign*s.velocity_rad_s for s in (rear, front)]
        cross.errors(out, ref.from_angles(a, b, u, v), algorithm)
        return out

    count = 0
    for source, a, b, da, db, _, _ in samples():
        if source != "cad_grid":
            continue
        side = "L" if count % 2 == 0 else "R"
        u, v = 3*da, 3*db  # 本组用不超过 3 rad/s 的合成杆速，不是实车限值。
        pair = []
        for label, angle, speed in ((side+"B", a, u), (side+"F", b, v)):
            ideal = cross.sample(channels[label], angle, speed, window.now_us)
            p, w = ideal.position.position_rad, ideal.velocity_rad_s
            actual = unpack(label, p, w)
            input_error["position_rad"] = max(input_error["position_rad"], abs(actual.position.position_rad-p))
            input_error["velocity_rad_s"] = max(input_error["velocity_rad_s"], abs(actual.velocity_rad_s-w))
            pair.append(actual)
        out = solve(*pair)
        expected = ref.from_angles(a, b, u, v)
        # 半个码宽加单精度余量。轴距之和乘角误差，限制轮心移动的距离。
        ep, ev = 12.5/65535 + 2e-6, 45/4095 + 5e-6
        reach = kin.THIGH + kin.SHANK
        dx = reach*ep
        dv = reach*(ev + 3*ep)  # 轮心速度误差包含读速误差和两根杆方向的误差。
        length = expected["length_m"]
        relative = dx / length
        # 单位方向的差不超过 2dx/L，算摆速时再考虑除以长度带来的误差。
        budget = dict(length_m=dx, swing_rad=math.asin(relative),
                      length_rate_m_s=dv + 2*relative*3*reach,
                      swing_rate_rad_s=(dv + 3*relative*3*reach)/(length-dx))
        cross.errors(out, expected, quantized, budget)
        count += 1
    require(count == 10000 and input_error["position_rad"] <= ep and input_error["velocity_rad_s"] <= ev,
            "样本覆盖或半码误差异常")

    # R1、L1 只借用归档位置。速度全为假设值，绝不把分次截图拼成同步速度。
    anchors = {}
    for name in ("left-l1", "right-r1"):
        path = HERE.parent / "MC02-0178-static-geometry-evidence" / (name+".json")
        case = json.loads(path.read_text(encoding="utf-8"))
        positions = {s["hip"]: s["display_position_rad"] for s in case["readings"]}
        side = case["side"]
        preview = kin.estimate(positions)
        static = ref.from_angles(preview["alpha_rad"], preview["beta_rad"], 0, 0)
        near_zero = []
        for vb, vf in itertools.product((2047, 2048), repeat=2):
            back = unpack(side+"B", positions[side+"B"], 0, vb)
            front = unpack(side+"F", positions[side+"F"], 0, vf)
            s = solve(back, front)
            near_zero.append(dict(back_code=vb, front_code=vf, length_rate_m_s=s.length_rate_m_s,
                                  swing_rate_rad_s=s.swing_rate_rad_s))
        anchors[case["id"]] = dict(assumed_zero_rates=static, adjacent_velocity_codes=near_zero,
                                    measured_rates=None)
    return dict(synthetic_grid=count, grid_feedback_payloads=2*count, peak_input_error=input_error,
                algorithm_max_abs=algorithm, quantization_max_abs=quantized, synthetic_velocity_examples=anchors,
                motor_output_authorized=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state_library", type=Path)
    parser.add_argument("protocol_library", type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(cross.host_library(args.state_library), args.protocol_library),
                     indent=2, allow_nan=False))
