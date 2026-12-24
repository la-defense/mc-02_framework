"""为主机 CTest 对照同一份 C 库和 Python 单腿模型。只用合成位置，不收发电机数据。"""
from __future__ import annotations

import argparse
import ctypes as ct
import json
import math
from pathlib import Path
import random

if __package__:
    from . import leg_kinematics as ref
else:
    import leg_kinematics as ref

CAD = ref.ZERO_FILE.parent.parent / "MC02-0178-leg-observation-evidence/cad-axes.json"
OK, ARGUMENT, UNREACHABLE, SINGULAR = range(4)

# 只比较两套计算的数值。中心差分要做小量相减，误差预算比直接比较宽。
LIMIT = {"angle_rad": 1e-12, "wheel_m": 1e-12, "length_m": 1e-12, "swing_rad": 1e-12,
         "jacobian_m_per_rad": 1e-12, "inverse_rad": 1e-10, "roundtrip_rad": 1e-10,
         "differential_m": 4e-10, "work_j": 6e-10}


class Position(ct.Structure):
    _fields_ = [("motor_id", ct.c_int), ("sign", ct.c_int),
                ("position_rad", ct.c_double), ("p0_rad", ct.c_double)]


class Angles(ct.Structure):
    _fields_ = [("alpha_rad", ct.c_double), ("beta_rad", ct.c_double)]


class Pose(ct.Structure):
    _fields_ = [("x_m", ct.c_double), ("z_m", ct.c_double), ("length_m", ct.c_double),
                ("swing_rad", ct.c_double), ("jacobian", (ct.c_double * 2) * 2)]


def host_library(path):
    """三个公开函数直接来自 CMake 本次构建的库，不在 Python 中复制 C 的算法。"""
    lib = ct.CDLL(str(path.resolve()))
    lib.WheelLegAnglesFromPositions.argtypes = [ct.POINTER(Position), ct.POINTER(Position), ct.POINTER(Angles)]
    lib.WheelLegForward.argtypes = [ct.POINTER(Angles), ct.POINTER(Pose)]
    lib.WheelLegInverse.argtypes = [ct.c_double, ct.c_double, ct.c_int, ct.POINTER(Angles)]
    for fn in (lib.WheelLegAnglesFromPositions, lib.WheelLegForward, lib.WheelLegInverse):
        fn.restype = ct.c_int
    return lib


def samples():
    """复用原 Python 测试的随机数次序，再逐项走一遍原 CAD 保存姿态附近的 100×100 网格。"""
    rng = random.Random(174)
    for i in range(10000):
        a = rng.uniform(-math.pi, math.pi)
        branch = 1 if i % 2 else -1
        b = a + branch * rng.uniform(0.05, math.pi - 0.05)
        # 前两项为角微动方向，后两项为检验虚功的力分量。
        yield "random", a, b, *(rng.uniform(-1, 1) for _ in range(4))

    parts = json.loads(CAD.read_text(encoding="utf-8"))["parts"]
    points = {k: next(p["axes"][k]["YZ_mm"] for p in parts if k in p["axes"]) for k in "HKU"}
    hx, hz = points["H"]

    def direction(k):
        x, z = points[k]
        return math.atan2(x - hx, hz - z)  # 只用 CAD 平面比较方向，不推断车架安装方向。

    a, b = direction("K"), direction("U")  # 前侧辅助杆 HU 与 KW 同向。
    offsets = [math.radians(-15 + 30*i/99) for i in range(100)]
    for i, da in enumerate(offsets):
        for j, db in enumerate(offsets):
            yield "cad_grid", a + da, b + db, (i - 49.5)/50, (j - 49.5)/50, 0.6, -0.8


def require(condition, detail):
    """即使用 python -O 运行，也不能跳过对照失败。"""
    if not condition:
        raise ValueError(detail)


def check_edges(lib):
    """拒绝超范围和不确定的解，同时检查曾经有效的输出已被清掉。"""
    boundaries = [(0.04, 1, SINGULAR), (0.46, -1, SINGULAR),
                  (0.039, 1, UNREACHABLE), (0.461, -1, UNREACHABLE),
                  (0.3, 0, ARGUMENT), (math.nan, 1, ARGUMENT), (math.inf, 1, ARGUMENT)]
    for length, branch, expected in boundaries:
        q = Angles(1, 2)
        rc = lib.WheelLegInverse(0, -length, branch, q)
        require(rc == expected and q.alpha_rad == q.beta_rad == 0, f"逆解边界：{length}, {branch}, {rc}")
        try:
            ref.inverse(0, -length, branch)
        except ValueError:
            continue
        raise ValueError(f"Python 接受了不应有解的输入：{length}, {branch}")
    for b in (0.0, math.pi, 1e-7, math.pi - 1e-7):
        p = Pose()
        oracle = ref.forward(0, b)
        rc = lib.WheelLegForward(Angles(0, b), p)
        require(oracle["singular"] and rc == SINGULAR, f"共线检查：{b}")
        require(abs(p.length_m - oracle["length_m"]) < LIMIT["length_m"], f"共线腿长：{b}")
        require(not any(v for row in p.jacobian for v in row), f"共线时未清空雅可比：{b}")
    return len(boundaries) + 4


def check_near_limits(lib):
    """单测伸直、反折附近的误差放大。最靠近分界的两组也分别留在两侧，不押最后一位。"""
    total = singular = 0
    peak_angle = peak_wheel = 0.0
    gaps = (0, 1e-8, 1e-7, 1e-6, 1.2e-6, 1.8e-6, 2e-6, 1e-5, 1e-4, 1e-3, 0.01, 0.025)
    for branch in (-1, 1):
        for gap in gaps:
            for delta in (gap, math.pi - gap):  # 两杆同向和反向都要核对。
                for i in range(-32, 33):
                    a = i * math.pi / 16
                    b = a + branch * delta
                    p, inv = Pose(), Angles(1, 2)
                    oracle = ref.forward(a, b)
                    rc = lib.WheelLegForward(Angles(a, b), p)
                    require(math.hypot(p.x_m - oracle["x_m"], p.z_m - oracle["z_m"]) < LIMIT["wheel_m"],
                            f"共线附近的轮心不符：{a}, {b}")
                    status = lib.WheelLegInverse(p.x_m, p.z_m, branch, inv)
                    total += 1
                    if oracle["singular"]:
                        require(rc == status == SINGULAR and inv.alpha_rad == inv.beta_rad == 0
                                and not any(x for row in p.jacobian for x in row), f"未拒绝共线：{a}, {b}")
                        singular += 1
                        continue
                    require(rc == status == OK and math.sin(inv.beta_rad-inv.alpha_rad)*branch > 0,
                            f"边界内弯曲分支不符：{a}, {b}")
                    error = max(abs(math.remainder(inv.alpha_rad-a, math.tau)),
                                abs(math.remainder(inv.beta_rad-b, math.tau)))
                    # 靠近共线时同样的位置误差会放大为更大的角差，另查轮心能否闭合。
                    again = Pose()
                    require(lib.WheelLegForward(inv, again) == OK, "逆解回算失败")
                    closure = math.hypot(again.x_m-p.x_m, again.z_m-p.z_m)
                    require(error < 1e-8 and closure < 1e-12, f"边界往返误差：{error}, {closure}")
                    peak_angle = max(peak_angle, error)
                    peak_wheel = max(peak_wheel, closure)
    require(total == 3120 and singular == 1300, "共线两侧的覆盖范围改变")
    return dict(samples=total, singular=singular, regular=total-singular,
                angle_roundtrip_max_rad=peak_angle, wheel_roundtrip_max_m=peak_wheel)


def compare(lib):
    """用显式传入的估计表合成同一姿态的两路位置，不将各自摆拍的读数组成整腿。"""
    record = json.loads(ref.ZERO_FILE.read_text(encoding="utf-8"))
    require(record["status"] == "offline_estimates_only" and record["motor_output_authorized"] is False
            and record["qualified_for_calibration"] is False, "本测试仅支持离线估计表")
    motors = record["channels"]
    require({k: v["id"] for k, v in motors.items()} == ref.LABELS, "电机编号不符")
    peaks = {k: 0.0 for k in LIMIT}
    counts = {"random": 0, "cad_grid": 0, "left": 0, "right": 0, "positive": 0, "negative": 0}
    edges = check_edges(lib)

    def check(key, error):
        value = abs(error)
        require(math.isfinite(value) and value <= LIMIT[key],
                f"样本 {i} ({group}): {key} 差值 {value}，上限 {LIMIT[key]}")
        peaks[key] = max(peaks[key], value)

    def position(motor, angle):
        # 读数与零位在同一连续分支。这里只检验软件配对和换算，不证明实车方向。
        p = motor["p0_rad"] + motor["sign"] * angle
        return Position(motor["id"], motor["sign"], p, motor["p0_rad"])

    for i, (group, a, b, da, db, fx, fz) in enumerate(samples()):
        counts[group] += 1
        side = "L" if i % 4 < 2 else "R"  # 两种弯曲方向都分到左右两侧。
        counts["left" if side == "L" else "right"] += 1
        rear, front = motors[side+"B"], motors[side+"F"]
        rb, rf = position(rear, a), position(front, b)
        pair = (rb, rf) if i % 8 < 4 else (rf, rb)  # 两种到达顺序都要检查。
        q, pose, inverse = Angles(), Pose(), Angles()
        require(lib.WheelLegAnglesFromPositions(*pair, q) == OK, f"样本 {i} 配对失败")
        a, b = ref.angle(rear, rb.position_rad), ref.angle(front, rf.position_rad)
        check("angle_rad", q.alpha_rad - a)
        check("angle_rad", q.beta_rad - b)

        require(lib.WheelLegForward(q, pose) == OK, f"样本 {i} 正解失败")
        oracle = ref.forward(a, b)
        require(not oracle["singular"], f"样本 {i} 误入共线区域")
        check("wheel_m", math.hypot(pose.x_m - oracle["x_m"], pose.z_m - oracle["z_m"]))
        check("length_m", pose.length_m - oracle["length_m"])
        check("swing_rad", math.remainder(pose.swing_rad - oracle["swing_rad"], math.tau))

        branch = 1 if math.sin(b-a) > 0 else -1
        counts["positive" if branch == 1 else "negative"] += 1
        require(lib.WheelLegInverse(pose.x_m, pose.z_m, branch, inverse) == OK, f"样本 {i} 逆解失败")
        aa, bb = ref.inverse(pose.x_m, pose.z_m, branch)  # 传同一个轮心，隔离正解误差。
        for found, expected, original in ((inverse.alpha_rad, aa, a), (inverse.beta_rad, bb, b)):
            # ±π 两侧的等价表示可差一整圈。只对方向差折回，原始电机读数不能这样处理。
            check("inverse_rad", math.remainder(found - expected, math.tau))
            check("roundtrip_rad", math.remainder(found - original, math.tau))

        for row, expected in zip(pose.jacobian, ref.jacobian(a, b)):
            for actual, target in zip(row, expected):
                check("jacobian_m_per_rad", actual - target)
        # 用两次独立的 Python 正解求中心差分。再核对 F·δr 与 (JᵀF)·δq。
        h = 1e-6
        plus, minus = ref.forward(a+h*da, b+h*db), ref.forward(a-h*da, b-h*db)
        dx = (plus["x_m"] - minus["x_m"]) / (2*h)
        dz = (plus["z_m"] - minus["z_m"]) / (2*h)
        (xa, xb), (za, zb) = pose.jacobian
        check("differential_m", xa*da + xb*db - dx)
        check("differential_m", za*da + zb*db - dz)
        check("work_j", (fx*xa + fz*za)*da + (fx*xb + fz*zb)*db - (fx*dx + fz*dz))

    require(counts["random"] == counts["cad_grid"] == counts["left"] == counts["right"] == 10000,
            f"样本不完整：{counts}")
    require(min(counts["positive"], counts["negative"]) >= 5000, f"缺少弯曲分支：{counts}")
    return dict(synthetic_poses=counts["random"] + counts["cad_grid"], coverage=counts,
                edge_cases=edges, max_abs_difference=peaks, tolerance=LIMIT, near_limits=check_near_limits(lib))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("library", type=Path, help="CMake 生成的 wheel_leg_kinematics_host 动态库")
    print(json.dumps(compare(host_library(parser.parse_args().library)), indent=2, allow_nan=False))
