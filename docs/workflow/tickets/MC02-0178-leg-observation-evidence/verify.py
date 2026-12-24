"""复算 MC02-0178 实拍记录。默认只读仓库内的数据；传入 --media 或 --cad 可核对本机原件。"""

import argparse
import cmath
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]


def check(ok, message):
    """数据不符时停下并指出原因，避免把错误点位继续传给后面的计算。"""
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def vector(points, pair):
    """用复数实部、虚部存两个坐标，返回从首字母到尾字母的有向线段。"""
    return complex(*points[pair[1]]) - complex(*points[pair[0]])


def along_across(direction, arm):
    # 把参考杆旋到水平朝右；结果的两个分量分别沿杆和垂直于杆。
    return arm * direction.conjugate() / abs(direction)


def check_motor_map(obs):
    """按标签查配置，不假设数组顺序等于某一条腿的顺序。"""
    config = read(ROOT / obs["hips_source"])
    ids = {m["label"]: m["can_id"] for m in config["hips"]}
    top = obs["photo_2"]["label_centres_px"]
    drive = obs["confirmed_by_owner"]["both_sides"]
    teeth = obs["confirmed_by_owner"]["all_four_external_chains"]
    check(teeth == {"driver_teeth": 19, "driven_teeth": 19}, "核对实车外链齿数")
    check(obs["confirmed_by_owner"]["usable_hip_zero_records"] is False, "零位依据有变")
    check(all(m["zero_rad"] is None and m["feedback_sign"] is None for m in obs["hips"]),
          "未标定时不填零位或正负号")
    check(len(obs["hips"]) == len(ids) == len(top) == 4, "四髋记录数量不对")
    for m in obs["hips"]:
        label = m["label"]
        check(ids[label] == m["configured_id"], f"{label} 与只读配置不符")
        u, v = top[label]
        side = "left" if v < obs["photo_2"]["size_px"][1] / 2 else "right"
        end = "front" if u > obs["photo_2"]["size_px"][0] / 2 else "rear"
        check((m["side"], m["position"], m["segment"]) == (side, end, drive[end]), label)
    for side, expected in (("left", [4, 1]), ("right", [3, 2])):
        by_part = {m["segment"]: ids[m["label"]] for m in obs["hips"] if m["side"] == side}
        pair = [by_part["thigh"], by_part["shank"]]
        check(pair == expected, f"{side} 大腿、小腿取数顺序错误")
        print(f"{side}: 大腿、小腿配置 ID {pair}")


def check_cad(cad):
    """核对相邻零件是否共轴，再看两组平行四边形及短臂的朝向。单位 mm。"""
    points = {}
    for key in "HKWUMVST":
        hits = [p["axes"][key]["YZ_mm"] for p in cad["parts"] if key in p["axes"]]
        check(len(hits) == 2 and math.dist(*hits) < 0.01, f"{key} 轴心不符")
        points[key] = hits[0]

    def v(pair):
        return vector(points, pair)

    tire = next(p for p in cad["parts"] if p["name"] == "外胎.SLDPRT")
    check(abs(tire["axes"]["W"]["r_mm"] - 60) < 0.01, "原 CAD 外胎半径不符")
    for pair, length in {"HK": 210, "KW": 250, "HM": 100, "MK": 110, "HU": 100,
                         "UV": 100, "MV": 100, "ST": 110, "HW": 144.6423}.items():
        check(abs(abs(v(pair)) - length) < 0.01, f"{pair} 轴距不符")
    for a, b, ratio in (("HU", "MV", 1), ("UV", "HM", 1), ("MS", "KT", 1),
                        ("ST", "MK", 1), ("HU", "KW", 0.4), ("HM", "HK", 10/21)):
        check(abs(v(a) - ratio * v(b)) < 0.005, f"{a} 与 {b} 的方向或长度比例不符")
    for axis, arm in (("KW", "KT"), ("MV", "MS")):
        # 短臂向回 70，侧偏 30；侧偏的符号仅适用于这份装配的 YZ 坐标次序。
        check(abs(along_across(v(axis), v(arm)) - complex(-70, -30)) < 0.005, arm)
    print(f"CAD: 8 处共轴，双闭环与短臂方向相符，保存姿态 HW = {abs(v('HW')):.4f} mm")

    check(len(cad["sprockets"]) == 4, "缺少链轮")
    for part in cad["sprockets"]:
        seats = part["seat_centres_local_yz_mm"]
        check(len(seats) == part["tip_count"] == part["seat_count"] == 19, part["name"])
        for i, seat in enumerate(seats):
            # i 为 0 时也计算最后一个齿槽到第一个齿槽的间距。
            check(abs(math.dist(seat, seats[i - 1]) - 12.7) < 0.001, part["name"])
            ray = complex(*seat) / complex(*seats[i - 1])
            gap = math.atan2(ray.imag, ray.real)
            check(abs(gap - math.tau / 19) < 1e-5, part["name"])
    print("CAD: 四种链轮各 19 齿，76 个相邻齿槽中心弦长均为 12.70 mm")
    check_linkage(v)


def circle_joint(a, b, r, s, branch):
    """从两端轴心及杆长求公共孔位。两圆相切或重合时，不能靠这一步区分装配分支。"""
    distance = abs(b - a)
    check(distance > 1e-8, "两轴心重合")
    # 两个圆方程相减，得到交点沿 a→b 方向的投影。
    along = (r*r - s*s + distance*distance) / (2*distance)
    # 用勾股定理求交点到两圆心连线的垂距；没有两个交点时不继续。
    square = r*r - along*along
    check(square > 1e-8, "两圆无交点或处于切点")
    # 乘以 i 相当于在当前平面内转 90°，branch 指定取哪一侧。
    return a + (b - a) / distance * complex(along, branch * math.sqrt(square))


def check_linkage(v):
    """在保存姿态附近转动两路输入，先从孔距解出 V、T，再与两段杆的轮心公式对照。"""
    # 按原总装的两个三角形确定交点在哪一侧，无须预先知道轮心位置。
    first = math.copysign(1, (v("UV") / v("UM")).imag)
    second = math.copysign(1, (v("ST") / v("SK")).imag)
    # 以 H 为原点。下列偏转量仅供数学核对，不是电机命令或实车允许行程。
    turns = [cmath.rect(1, math.radians(-15 + 30*i/99)) for i in range(100)]
    error_w = error_length = error_equal = 0.0
    for back in turns:
        # 后侧带大腿，M 和 K 随同一块主板转动。
        m, k = v("HM") * back, v("HK") * back
        for front in turns:
            # 前侧带动辅助杆 HU，从 U、M 分别按 UV、MV 画圆得到 V。
            u = v("HU") * front
            joint_v = circle_joint(u, m, abs(v("UV")), abs(v("MV")), first)
            # 三孔件形状不变，用 MV 的转动带出同一零件上的 S。
            s = m + (joint_v - m) / v("MV") * v("MS")
            t = circle_joint(s, k, abs(v("ST")), abs(v("KT")), second)
            # 小腿的 KT、KW 也在同一零件上，用求出的短臂方向恢复轮心。
            wheel = k + (t - k) / v("KT") * v("KW")
            # 对照模型只使用 HK、HU 的方向和两段名义轴距，不使用求出的 V、T。
            simple = 210 * k / abs(k) + 250 * u / abs(u)
            error_w = max(error_w, abs(wheel - simple))
            # 两杆方向差与选哪根固定坐标轴为零无关。
            length = math.sqrt(210**2 + 250**2 + 2*210*250*math.cos(cmath.phase(u/k)))
            error_length = max(error_length, abs(abs(wheel) - length))
            if back == front:
                error_equal = max(error_equal, abs(abs(wheel) - abs(v("HW"))))
    check(max(error_w, error_length, error_equal) < 0.001, "两种轮心算法不一致")
    print(f"合成 {len(turns)**2} 组：轮心最大差 {error_w:.6f} mm，腿长最大差 {error_length:.6f} mm")
    print(f"其中 {len(turns)} 组同向等角偏转：腿长最大变化 {error_equal:.6g} mm")


def check_anchors(obs):
    """只比较画面上的方向和位移，三个轮心出画的时刻不填坐标。"""
    setup = obs["confirmed_by_owner"]
    check(setup["photo_1_near_leg"] == "left" and setup["photo_1_pose"] == "natural_hang"
          and setup["video_near_leg"] == "right",
          "按车主更正：图一左腿，视频右腿")
    check(setup["photo_2_vehicle_front"] == "image_right" and setup["same_assembly"] is True,
          "俯视图朝向或装配记录有变")
    check(setup["video_chassis"] == "upright" and setup["video_input"] == "moved_by_hand"
          and setup["video_motor_control"] is False, "不能把正放手动片段当电机控制记录")
    frames = {p["frame"]: p for p in obs["video"]["hand_landmarks_px"]}
    check(len(frames) == 11, "关键帧数量不符")
    visible = [p for p in frames.values() if p["W"] is not None]
    check([i for i, p in frames.items() if p["W"] is None] == [168, 240, 330], "检查出画帧")
    left = obs["photo_1"]["landmarks_px"]
    check(left["S"] is None, "图一的 S 被遮挡")

    def offset(p):
        return along_across(vector(p, "KW"), vector(p, "KT")).imag

    check(offset(left) > 0 and all(offset(p) < 0 for p in visible), "核对侧别、K/W/T 点位")
    print(f"KT 相对 KW 的图上侧偏：图一 {offset(left):+.1f} px，视频 {len(visible)} 帧均为负")
    for pair in ("HK", "HW"):
        delta = vector(frames[60], pair) - vector(frames[0], pair)
        print(f"前 2 s，以 H 为参照，{pair[1]} 在图上移动了 {abs(delta):.1f} px")
    for a, b, samples in (("HK", "UV", frames.values()), ("MV", "KW", visible)):
        ratios = [vector(p, a) / vector(p, b) for p in samples]
        angles = [abs(math.degrees(math.atan2(z.imag, z.real))) for z in ratios]
        print(f"{a} 与 {b} 投影夹角：中位 {statistics.median(angles):.2f}°，最大 {max(angles):.2f}°")
    return frames


def check_wrap(anchors):
    """按连续帧计算图上角增量；缺帧时不跨过空段做差。"""
    with (HERE / "right-wrap.csv").open(encoding="utf-8", newline="") as fp:
        rows = list(csv.DictReader(fp))
    check([int(row["frame"]) for row in rows] == list(range(60, 129)), "60 至 128 帧不连续")
    angles = {}
    errors = []
    for row in rows:
        i = int(row["frame"])
        check(0 <= float(row["K_roundtrip_px"]) < 0.5, f"第 {i} 帧膝轴跟踪往返误差过大")
        points = {k: [float(row[f"{k}_{axis}_px"]) for axis in "uv"] for k in "KW"}
        check(all(0 <= u < 1280 and 0 <= v < 720 for u, v in points.values()), f"第 {i} 帧坐标越界")
        if i in anchors:
            errors.extend(math.dist(points[k], anchors[i][k]) for k in "KW")
        ray = vector(points, "KW")
        # 屏幕向下为 0，朝画面右侧为正，不能当成机体角或电机读数。
        angles[i] = math.atan2(ray.real, ray.imag)
    check(len(errors) == 8 and max(errors) < 4, "四个时刻的 K、W 与人工点位不符")
    print(f"跟踪与人工点位最大偏差 {max(errors):.2f} px（仅 4 帧 × 2 点）")
    jumps = []
    for i in range(61, 129):
        raw = angles[i] - angles[i - 1]
        step = math.atan2(math.sin(raw), math.cos(raw))
        check(abs(math.degrees(step)) < 10, f"第 {i} 帧变化异常，检查跟踪")
        if abs(raw) > math.pi:
            jumps.append(i)
            print(f"{i-1}→{i}：直接相减 {math.degrees(raw):+.2f}°，最短增量 {math.degrees(step):+.2f}°")
    check(jumps == [77, 91, 120], "跨界样例有变")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--media", type=Path, help="本机 left.jpg、top.jpg、leg.mp4 的目录")
    parser.add_argument("--cad", type=Path, help="原始总装与零件的共同上级目录")
    args = parser.parse_args()
    obs = read(HERE / "observations.json")
    cad = read(HERE / "cad-axes.json")
    check_motor_map(obs)
    check_cad(cad)
    check_wrap(check_anchors(obs))
    if args.media:
        for name in ("photo_1", "photo_2", "video"):
            obj = obs[name]
            path = args.media / obj["local_copy"]
            check(path.stat().st_size == obj["bytes"] and sha256(path) == obj["sha256"], str(path))
        print("原始实拍：3 份大小、SHA256 相符")
    if args.cad:
        parts = [cad["assembly"], *cad["parts"], *cad["sprockets"]]
        files = {p.name: p for p in args.cad.rglob("*") if p.is_file()}
        for part in parts:
            check(sha256(files[part["name"]]) == part["sha256"], part["name"])
        print(f"原 CAD：{len(parts)} 份 SHA256 相符（未重新解析 CAD）")


if __name__ == "__main__":
    main()
