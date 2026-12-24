"""调用实际 C 函数，和独立解析式、位置时间差分对照。不打开设备、不写标定。"""
import argparse
import ctypes as ct
import json
import math
from pathlib import Path

if __package__:
    from . import compare_kinematics as base, leg_kinematics as kin, leg_state as ref
else:
    import compare_kinematics as base
    import leg_kinematics as kin
    import leg_state as ref

OK, ARGUMENT, SINGULAR, FUTURE, STALE, SKEW = range(6)
FIELDS = ("length_m", "swing_rad", "length_rate_m_s", "swing_rate_rad_s")
# 限制的是数值实现间的差，和实车精度或运行限值无关。
LIMIT = dict(zip(FIELDS, (1e-12, 1e-12, 1e-12, 1e-10)))
FD_LIMIT = {"length_rate_m_s": 2e-9, "swing_rate_rad_s": 1e-7}


class Rates(ct.Structure):
    _fields_ = [("alpha_rate_rad_s", ct.c_double), ("beta_rate_rad_s", ct.c_double)]


class State(ct.Structure):
    _fields_ = [(key, ct.c_double) for key in FIELDS]


class Sample(ct.Structure):
    _fields_ = [("position", base.Position), ("velocity_rad_s", ct.c_double), ("sample_us", ct.c_uint64)]


class Window(ct.Structure):
    _fields_ = [("now_us", ct.c_uint64), ("max_age_us", ct.c_uint32), ("max_skew_us", ct.c_uint32)]


def host_library(path):
    """两条入口都来自本次构建的主机共享库。"""
    lib = base.host_library(path)
    lib.WheelLegStateFromAngles.argtypes = [ct.POINTER(t) for t in (base.Angles, Rates, State)]
    lib.WheelLegStateFromFeedback.argtypes = [ct.POINTER(t) for t in (Sample, Sample, Window, State)]
    lib.WheelLegStateFromAngles.restype = lib.WheelLegStateFromFeedback.restype = ct.c_int
    return lib


def errors(output, expected, maxima, limits=LIMIT):
    """只对摆角本身按整圈等价比较，不能折回摆速或丢掉符号。"""
    for key, tol in limits.items():
        diff = getattr(output, key) - expected[key]
        if key == "swing_rad":
            diff = math.remainder(diff, math.tau)
        base.require(abs(diff) <= tol, f"{key} 差值 {diff} 超出 {tol}，参考值 {expected[key]}")
        maxima[key] = max(maxima.get(key, 0.0), abs(diff))


def time_difference(path, step):
    """只调用四个时刻的旧位置正解，不在差分中使用雅可比或解析速度公式。"""
    def pair(dt):
        lo = kin.forward(*path(-dt))
        hi = kin.forward(*path(dt))
        # 两侧可能刚好跨过 ±π，先取短弧再合并不同步长的差。
        return (hi["length_m"] - lo["length_m"],
                math.remainder(hi["swing_rad"] - lo["swing_rad"], math.tau))

    small, wide = pair(step), pair(2*step)
    return {key: (8*x - y) / (12*step) for key, x, y in zip(FIELDS[2:], small, wide)}


def sample(channel, angle, rate, time_us):
    """按指定通道反向生成测试输入。速度变换不包含位置参考。"""
    sign, zero = channel["sign"], channel["p0_rad"]
    position = base.Position(channel["id"], sign, zero + sign*angle, zero)
    return Sample(position, sign*rate, time_us)


def check_rejection(api):
    """检查 ARM 与主机是否同样拒绝混侧、缺帧、未来、过期、错时及超量程。"""
    window = Window(2**32 + 950, 1000, 100)
    now = window.now_us
    first = Sample(base.Position(1, -1, 1, 2), -1, now-1000)
    second = Sample(base.Position(4, -1, 0, 0), -2, now-900)
    cases = [(3, 0, -2, now-900, ARGUMENT), (1, 0, -2, now-900, ARGUMENT),
             (4, 0, math.nan, now-900, ARGUMENT), (4, 0, 45.01, now-900, ARGUMENT),
             (4, math.inf, 1, now-900, ARGUMENT), (4, 0, 0, 0, ARGUMENT),
             (4, 0, 0, now+1, FUTURE), (4, 0, 0, now-1001, STALE),
             (4, 0, 0, now-899, SKEW), (4, -1, 2, now-900, SINGULAR)]
    out = State()
    rc = api.WheelLegStateFromFeedback(first, second, window, out)
    base.require(rc == OK, "恰好处于时间上限的样本被拒绝")
    errors(out, ref.from_angles(0, 1, 2, 1), {})
    for motor_id, p, speed, tick, expected in cases:
        other = Sample(base.Position(motor_id, -1, p, 0), speed, tick)
        out = State(1, 2, 3, 4)
        rc = api.WheelLegStateFromFeedback(first, other, window, out)
        base.require(rc == expected and bytes(out) == bytes(State()), f"错误路径 {motor_id, p, speed, tick}: {rc}")
    return len(cases)


def near_collinear(api):
    """分别逼近伸直和折叠处；共线分支检查清零，其余仍与解析式比较。"""
    gaps = (0, 1e-8, 1e-7, 1e-6, 1.2e-6, 1.8e-6, 2e-6, 1e-5, 1e-4, 1e-3, 0.01, 0.025)
    peak, total, rejected = {}, 0, 0
    for sign in (-1, 1):
        for gap in gaps:
            for distance in (gap, math.pi-gap):
                for i in range(-32, 33):
                    a = i*math.pi/16
                    b = a + sign*distance
                    out = State(1, 2, 3, 4)
                    rc = api.WheelLegStateFromAngles(base.Angles(a, b), Rates(45, -45), out)
                    total += 1
                    if kin.forward(a, b)["singular"]:
                        base.require(rc == SINGULAR and bytes(out) == bytes(State()), "共线时留下了状态")
                        rejected += 1
                    else:
                        base.require(rc == OK, "边界内的非共线姿态被拒绝")
                        errors(out, ref.from_angles(a, b, 45, -45), peak)
    base.require((total, rejected) == (3120, 1300), "边界扫描覆盖数改变")
    return dict(total=total, singular=rejected, regular=total-rejected, max_abs=peak)


def trajectory(api):
    """两杆变速往复，共同摆动跨越 ±π；直接从轨迹的时间函数取另四个采样点。"""
    def path(t):
        a = 3.0 + 0.8*math.sin(2*t)
        return a, a + 0.85 + 0.5*math.cos(3*t)

    rates, peak, previous, wraps = {}, {}, None, 0
    for i in range(2049):
        t = math.tau*i/2048
        a, b = path(t)
        u = 1.6*math.cos(2*t)
        v = u - 1.5*math.sin(3*t)
        out = State()
        base.require(api.WheelLegStateFromAngles(base.Angles(a, b), Rates(u, v), out) == OK, "时序解算失败")
        errors(out, ref.from_angles(a, b, u, v), peak)
        errors(out, time_difference(lambda dt: path(t+dt), 1e-4), rates, FD_LIMIT)
        if previous is not None and abs(out.swing_rad - previous) > math.pi:
            wraps += 1
        previous = out.swing_rad
    base.require(wraps >= 2, "轨迹未跨过 ±π")
    return dict(count=2049, wrap_crossings=wraps, max_abs=peak, max_time_difference=rates)


def compare(api):
    table = json.loads(kin.ZERO_FILE.read_text(encoding="utf-8"))["channels"]
    direct, paired, timed = {}, {}, {}
    orders = {"1_4": 0, "4_1": 0, "2_3": 0, "3_2": 0}
    counts = {"random": 0, "cad_grid": 0}
    window = Window(8000000, 2000, 0)  # 同刻合成数据，不为实车指定时限。
    for i, (source, a, b, da, db, _, _) in enumerate(base.samples()):
        counts[source] += 1
        u, v = 45*da, 45*db
        expected = ref.from_angles(a, b, u, v)
        out = State()
        rc = api.WheelLegStateFromAngles(base.Angles(a, b), Rates(u, v), out)
        base.require(rc == OK, f"杆角入口误拒绝 {i}: {rc}")
        errors(out, expected, direct)
        # 最大单杆步长 0.0001 rad，避免高速输入让角度跨越一整圈。
        dt = 1e-4 / max(1.0, abs(u), abs(v))
        errors(out, time_difference(lambda t: (a+u*t, b+v*t), dt), timed, FD_LIMIT)

        side = "L" if i % 2 == 0 else "R"
        back = sample(table[side+"B"], a, u, window.now_us)
        front = sample(table[side+"F"], b, v, window.now_us)
        first, second = (front, back) if i % 4 < 2 else (back, front)
        orders[f"{first.position.motor_id}_{second.position.motor_id}"] += 1
        observed = State()
        rc = api.WheelLegStateFromFeedback(first, second, window, observed)
        base.require(rc == OK, f"双路入口误拒绝 {i}: {rc}")
        errors(observed, expected, paired)
    base.require(counts == {"random": 10000, "cad_grid": 10000} and set(orders.values()) == {5000},
                 "姿态、侧别或输入次序缺失")
    return dict(source="synthetic_only", counts=counts, id_orders=orders, limit=LIMIT,
                time_difference_limit=FD_LIMIT, direct_max_abs=direct, feedback_max_abs=paired,
                max_time_difference=timed, near_collinear=near_collinear(api), trajectory=trajectory(api),
                rejected_feedback=check_rejection(api), motor_output_authorized=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("library", type=Path)
    print(json.dumps(compare(host_library(parser.parse_args().library)), indent=2, allow_nan=False))
