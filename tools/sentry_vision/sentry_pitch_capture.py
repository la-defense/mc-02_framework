"""哨兵综合视觉版的 DAPLink 只读记录。默认不连接，不能启动服务、复位、写内存或发送控制帧。

--check-* 只查本机文件。实测须核对已烧录固件和主控身份。--unloaded 检查双下无输出，允许准备完成。
--standby 要求全程 READY；--idle 要求全程 SAFE 未准备。只有后者能用于核对 --passive-after 的前置条件。
--track-0212-after 只认已烧录的 MC02-0212 和独立的 --standby 全程记录，不能给其他版本使用。
每次完整读回的数据先写 raw.jsonl。--record-only 记录双下停发时的状态变化，不作为接入凭证。
现场试验仍须另行授权，任何只读结果都不授予动作许可。
"""

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sys
import struct
import time

if __package__:
    from ..boards.mc02 import probe_snapshot_live as live
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "boards/mc02"))
    import probe_snapshot_live as live


ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "firmware" / "latest" / "Basic_Framework_MC02_commissioning_integrated_vision.elf"
DTCM = (0x20000000, 0x20020000)
MAIN = (live.SNAPSHOT_RAM_START, live.SNAPSHOT_RAM_END)
HEADER = (0x32525053, 3, 72, 144, 20)  # SPR2、版本、槽数、每槽字节、普通记录间隔。
COUNT, SIZE = HEADER[2:4]
WORDS = SIZE // 4
BATCH = 128 // WORDS  # 只读接口每条命令最多取 128 字。
WINDOW_MS, TAIL_MS = 120000, 5000
MASK = 0xFFFFFFFF


# SP 帧长没有变化。只有这一对已验证的镜像标识才能把模式 2 解释为只跟踪。
TRACK_ID = "8ef2914abbd8030f48dee4defb581536cc1d5836"
TRACK_ELF = "24a4bd80aa9c968b8764c222c8fa6882fe49b4e475b9c0b8ef37170248b3b7ef"


class Stop(RuntimeError):
    """本轮不合格。停止读取后不得自动重试。"""


def require(condition, reason):
    if not condition:
        raise Stop(reason)


def digest(path):
    value = hashlib.sha256()
    with Path(path).open("rb") as source:
        for block in iter(lambda: source.read(65536), b""):
            value.update(block)
    return value.hexdigest()


def build_id(elf):
    """核对 ELF32 里的 GNU Build ID 节及其两端的链接符号，不从文件名推断版本。"""
    start = live._read_elf_symbol(elf, "__mc02_build_id_note_start__")[0]
    end = live._read_elf_symbol(elf, "__mc02_build_id_note_end__")[0]
    image = Path(elf).read_bytes()
    offset = struct.unpack_from("<I", image, 32)[0]
    width, n = struct.unpack_from("<HH", image, 46)
    require(width == 40 and offset + width * n <= len(image), "ELF 节表异常")
    notes = []
    for index in range(n):
        section = struct.unpack_from("<10I", image, offset + width * index)
        if section[1] == 7 and section[3] == start and section[5] == end - start == 36:
            notes.append(image[section[4]:section[4] + 36])
    require(len(notes) == 1 and len(notes[0]) == 36 and
            notes[0][:16] == struct.pack("<III4s", 4, 20, 3, b"GNU\0"), "缺少唯一的固件 Build ID")
    return notes[0][16:]


def layout(elf):
    """只允许主 RAM 内的身份对象和 DTCM 内的整个记录环，禁止外部传入地址。"""
    elf = Path(elf)
    fingerprint = digest(elf)
    ring, size, contents = live._read_elf_symbol(str(elf), "sentry_pitch_ring")
    left = live._read_elf_symbol(str(elf), "__imu_trace_start__")[0]
    right = live._read_elf_symbol(str(elf), "__imu_trace_end__")[0]
    require(not contents and size == 32 + SIZE * COUNT and ring % 32 == 0 and
            DTCM[0] <= left <= ring < ring + size <= right <= DTCM[1], "记录环越界或版本不符")
    identity, length, _ = live._read_elf_symbol(str(elf), "bsp_observation_identity")
    require(length == 48 and MAIN[0] <= identity < identity + length <= MAIN[1], "身份对象地址错误")
    _, length, template = live._read_elf_symbol(str(elf), "bsp_observation_identity_template")
    require(length == len(template) == 28, "身份模板长度异常")
    bid = build_id(str(elf))
    # 前四字为布局，随后二十字节是 Build ID，最后三字是构建类型、板角色和模块掩码。
    expected = list(struct.unpack("<12I", template[:16] + bid + template[16:]))
    live.decode_identity_words(expected)
    require(digest(elf) == fingerprint, "核对期间 ELF 已变化")
    return dict(ring=ring, identity=identity, expected=expected, build_id=bid.hex(), sha256=fingerprint)


def installed():
    """旧版、未烧录候选或烧录记录不对应时，在建连接前退出。"""
    config = ROOT / "tools/boards/mc02/openocd_running_inspection.cfg"
    require(digest(config) == "744be13846f882cabd2ce8d8c0075555d483d3321cec0ea330d21333cb2668c4",
            "只读 OpenOCD 配置已变化，先重新核对")
    info = layout(APP)
    m = json.loads((APP.parent / "manifest.json").read_bytes())
    flash = m["last_flash"]
    require(m["product"] == "sentry" and m["board_role"] == "single" and
            m["preset"] == "commission-integrated-vision-rel" and
            m["flashed"] is True and flash["verified"] is True and flash["openocd_exit_code"] == 0 and
            m["build_id"] == flash["build_id"] == info["build_id"] and
            m["artifacts"][APP.name]["sha256"] == flash["elf_sha256"] == info["sha256"], "不是已核验的板上固件")
    return info


def blocks(previous, newest):
    """把连续的未读行分成最多三行的块。首次只取最新一行，不混入试验前历史。"""
    require(0 < newest <= MASK, "主控尚未发布完整记录")
    cursor = newest - 1 if previous is None else previous
    require(0 <= newest - cursor <= COUNT, "序号倒退、复位或未读数据已被覆盖")
    while cursor < newest:
        index = cursor % COUNT
        count = min(BATCH, COUNT - index, newest - cursor)
        yield index, count
        cursor += count


class Channel(live.OpenOCDTelnetClient):
    """一条回环连接，只读两个经 ELF 独立验证的区域。每批重新核对运行状态和身份。"""

    def __init__(self, info):
        self.info = info
        fields = dict(live.IDENTITY_SNAPSHOT_FIELDS)
        addresses = {"identity_words": info["identity"]}
        live._validate_snapshot_addresses(addresses, fields, MAIN)
        ring = info["ring"]
        ring_fields = {"header": live.SnapshotField("sentry_pitch_ring", "mdw", 32, 8)}
        ring_addresses = {"header": ring}
        # 每种长度都明确登记，不能通过拼接命令读取任意地址或越过环尾。
        for pos in range(COUNT):
            for n in range(1, min(BATCH, COUNT - pos) + 1):
                key = (pos, n)
                ring_fields[key] = live.SnapshotField("sentry_pitch_ring.slots", "mdw", 32, n * SIZE // 4)
                ring_addresses[key] = ring + 32 + pos * SIZE
        live._validate_snapshot_addresses(ring_addresses, ring_fields, DTCM)
        fields.update(ring_fields)
        addresses.update(ring_addresses)
        # 基类只接受精确的指令、地址、长度组合；两块 RAM 之间没有任何获准项。
        super().__init__("127.0.0.1", 4444, 0.65, addresses, fields, (DTCM[0], MAIN[1]))

    def _words(self, key):
        address = self.allowed_addresses[key]
        region = MAIN if key == "identity_words" else DTCM
        cmd = live._build_read_command(key, address, self.fields, region)
        reply = self.command(cmd)
        require(not any(t in reply.lower() for t in ("error:", "failed", "timed out")), "探针报错")
        return live._parse_memory_words(reply, address, self.fields[key].count)

    def batch(self, previous, *, save_block=None):
        """上一批完整结束后再计下一批的期限。阻塞、缺字、不匹配均不补读。"""
        require(self._socket is not None, "只读会话已断开")
        self._deadline = time.monotonic() + self.timeout
        self._socket.settimeout(self.timeout)
        live._require_running(self.command("targets"), "before pitch batch")
        require(self._words("identity_words") == self.info["expected"], "板上身份发生变化")
        live._require_running(self.command("targets"), "after identity")
        header = self._words("header")
        require(tuple(header[:5]) == HEADER and header[6:] == [0, 0], "记录头不符")
        for pos, n in blocks(previous, header[5]):
            start = time.perf_counter_ns()
            words = self._words((pos, n))
            end = time.perf_counter_ns()
            rows = [words[i:i + WORDS] for i in range(0, len(words), WORDS)]
            # 一次回包最多三行。先保存全块，避免核状态变化或首行告警时漏掉后两行。
            if save_block is not None:
                save_block(rows, start, end)
            live._require_running(self.command("targets"), "after pitch block")
            for raw in rows:
                yield raw, start, end
        if previous == header[5]:
            live._require_running(self.command("targets"), "after pitch header")


def _check_words(words, sequence):
    """独立核对行长、首尾序号和校验字。发生告警的行也可能是完整的。"""
    require(isinstance(words, (list, tuple)) and len(words) == WORDS
            and all(type(v) is int and 0 <= v <= MASK for v in words), "块长度或字值错误")
    require(words[0] == words[-1] == sequence != 0, "首尾不一致、重复、缺行或槽已被覆盖")
    check = 2166136261
    for value in words[:-2]:
        check = ((check ^ value) * 16777619) & MASK
    require(words[-2] == check, "记录校验不符")


def decode(words, sequence):
    """核对完整行，再按 C 端字段解码。没有实际计算或反馈的列保存为 null。"""
    _check_words(words, sequence)
    w, f, wire = words, words[7], words[8]
    require(f >> 26 == 0 and wire >> 31 == 0 and not w[29] and not w[9], f"记录布局、故障或告警异常 {w[9]:#x}/{w[29]:#x}")
    # 位序与 sentry_pitch_record.h 相同。电调接受参考不等于总线已经发送或力矩已经建立。
    names = ("rc", "ready", "cached", "online", "legal", "selected", "above", "inhibit",
             "published", "imu", "calculated", "accepted", "shoot", "friction", "safety",
             "healthy", "enabled", "decision", "revoked", "initial", "updated", "held", "wait_dm",
             "pose_topic", "after_gate", "gimbal_only")
    d = {name: bool(f & (1 << i)) for i, name in enumerate(names)}
    d.update(seq=sequence, tick=w[1], cycle=w[2], rx=w[3], rx_ms=w[4], crc_errors=w[5],
             mode2_count=w[6], crc16=wire & 65535, mode=wire >> 16 & 3, left=wire >> 18 & 3,
             right=wire >> 20 & 3, motion=wire >> 22 & 3, functions=wire >> 24 & 7, state=wire >> 27 & 15,
             faults=w[9], imu_seq=w[10], imu_ms=w[11], generation=w[22], stick=live._signed32(w[23]),
             radio_seq=w[25], tx_drops=w[28], alarms=w[29])
    require(all(d[k] for k in ("rc", "imu", "safety", "healthy", "imu_seq", "radio_seq", "cycle")),
            "遥控、IMU 或安全状态无效")
    require(d["left"] in (1, 2, 3) and d["right"] in (1, 2, 3) and d["state"] in (1, 3)
            and d["mode"] <= 2 and d["motion"] != 3 and not d["shoot"], "意外档位、状态或模式")
    # 两位只能表示旧的四档。核对独立标志和实体开关后，再还原第五档，避免和停机混淆。
    debug_position = (d["left"], d["right"]) == (2, 3)
    require(d["gimbal_only"] == (debug_position and d["ready"]), "仅云台标志与档位或准备资格不符")
    if debug_position:
        require(not d["motion"] and not d["selected"] and not d["friction"]
                and d["functions"] in (0, 2) and (d["ready"] or not d["functions"]),
                "仅云台档出现不允许的控制来源或许可")
        if d["gimbal_only"]:
            d["motion"] = 4
    require(int(d["calculated"]) == sum(d[k] for k in ("initial", "updated", "held"))
            and not (d["wait_dm"] and d["calculated"]), "控制器状态冲突或缺失")
    require(not d["accepted"] or d["calculated"], "驱动结果没有对应计算")
    require(not d["inhibit"] or (not d["friction"] and not d["functions"] & 4), "回程仍有发射许可")

    def number(i):
        # 只解释有来源的浮点字，未使用的缓存保留在 raw 中。
        x = struct.unpack("<f", struct.pack("<I", w[i]))[0]
        require(math.isfinite(x), f"第 {i} 字不是有限值")
        return x

    require(number(24) == 0.0, "非零拨弹参考")
    # 上一条提交后的更新都算入本条；失能边沿可以没有瞬时力矩，但仍包含最后几拍的统计。
    n = w[30]
    low, high, mean = number(31), number(32), number(33)
    if n:
        require(n <= 25 and -3.601 < low <= high < 3.601 and low - 1e-5 <= mean <= high + 1e-5,
                "力矩区间统计无效")
    else:
        require(low == high == mean == 0.0, "空区间带有历史力矩")
    if d["updated"]:
        require(n > 0 and low <= number(17) <= high, "更新值不在力矩统计内")
    d.update(ref_count=n, ref_min=low if n else None, ref_max=high if n else None, ref_mean=mean if n else None)
    calc = d["calculated"]
    d.update(request_deg=number(12) if d["cached"] and d["mode"] else None,
             published_deg=number(13) if d["published"] else None,
             goal_deg=number(14) if calc else None, angle_deg=number(15), rate_dps=number(16),
             torque_ref=number(17) if calc else None, dm_ms=w[18] if calc else None,
             dm_pos=number(19) if calc else None, dm_vel=number(20) if calc else None,
             dm_torque=number(21) if calc else None, decision_deg=number(26) if d["decision"] else None,
             calc_ms=w[27] if calc else None)
    # 失能姿态取于本拍结束处，允许比命令时刻晚几毫秒；有闭环计算则按其实际入参校验。
    if calc:
        require(0 <= w[27] - w[1] <= 5 and 0 <= w[27] - w[11] <= 5 and
                w[18] and 0 <= w[27] - w[18] <= 20, "闭环时钟或反馈过期")
        require(not d["initial"] or d["torque_ref"] == 0.0, "首次建立时基却有非零参考")
        require(abs(d["torque_ref"]) < 3.601 and -35.001 <= d["goal_deg"] <= 25.001, "目标或力矩超限")
    else:
        require(abs(w[1] - w[11]) <= 5 and number(17) == 0.0, "姿态过期或存在无来源的力矩")
    if d["published"]:
        require(-35.001 <= d["published_deg"] <= 25.001, "发布目标越界")
    if d["selected"]:
        require(d["legal"] and d["decision"] and d["online"] and d["request_deg"] is not None
                and d["after_gate"] and d["pose_topic"] and d["ready"] and d["rx"]
                and -35.001 <= d["request_deg"] <= 25.001 and 0 <= w[1] - w[4] <= 50, "选中的视觉帧不可信")
        require(not d["above"] or (d["inhibit"] and d["request_deg"] < 25.0), "回程方向或许可不符")
    d["paired"] = (calc and d["published"] and d["accepted"] and not d["revoked"]
                   and d["enabled"] and d["state"] == 1 and bool(d["functions"] & 2)
                   and abs(d["goal_deg"] - d["published_deg"]) < 0.001)
    d["visual_pair"] = d["paired"] and d["updated"] and d["selected"]
    return d


def quiet(d):
    """只有双下、无运动或机构许可才算停机。左下右中即使还没准备也不算。"""
    return ((d["left"], d["right"]) == (2, 2) and not d["motion"] and not d["functions"]
            and not d["calculated"] and not d["friction"] and not d["wait_dm"]
            and not d["selected"] and not d["published"] and not d["shoot"])


def idle(d):
    """前置验证比停机尾段更严：必须 SAFE，且没有 READY 资格、使能请求和在途控制帧。"""
    return (quiet(d) and d["state"] == 3 and not d["ready"] and not d["enabled"]
            and not d["online"] and not d["cached"] and not d["ref_count"])


def standby_only(d):
    """双下保持后可能有 READY 和使能请求；单独验证三类机构均无许可，不替代 SAFE。"""
    return (quiet(d) and d["state"] == 1 and d["ready"] and d["enabled"]
            and not d["online"] and not d["cached"] and not d["ref_count"])


def _write_rows(stream, records):
    """同一次读回的行一起写出并刷新，让另一个进程能立即读到整个回包。"""
    lines = (json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n" for row in records)
    stream.write("".join(lines))
    stream.flush()


def _line(stream, record):
    _write_rows(stream, (record,))


def _notice(msg):
    print(msg, flush=True)


def _bridge(last, d):
    """两次只读之间没有采样，拒绝明显重启、意外收帧或故障史变更。不能证明空窗内没有动作。"""
    require(all(d[k] > last[k] for k in ("seq", "cycle", "tick", "radio_seq", "imu_seq", "imu_ms"))
            and all(d[k] == last[k] for k in ("rx", "mode2_count", "crc_errors", "generation")),
            "与失能记录不连续或空窗内有新输入，不能继续")


def _tracking_input(bid, elf_sha, prior):
    """现场与离线重算都要核对版本和上一段最后一行，普通记录不能被改成新模式。"""
    require((bid, elf_sha) == (TRACK_ID, TRACK_ELF), "不是已核对的 MC02-0212 ELF")
    require(prior and standby_only(prior) and abs(prior["angle_deg"]) <= 8.0 and
            not any(prior[k] for k in ("rx", "crc_errors", "mode2_count", "faults", "alarms")),
            "缺少本版双下停发、已准备且无输出的前置行")


def _tracking_state(d, prev):
    """只观察实物拨杆和板上结果。任何发射相关状态、失去准备或越界都要求停止。"""
    require(d["ready"] and d["enabled"] and d["state"] == 1, "准备状态变化，停止跟踪观察")
    require(not (d["functions"] & 4 or d["friction"] or d["shoot"]), "出现发射许可或机构请求")
    require(-35.001 <= d["angle_deg"] <= 25.001, "实测俯仰角离开软件行程")
    # 单帧接收时使用本帧模式校对计数。多帧跨过本拍时只能保留原始数据，不能逐帧验收。
    if prev is not None:
        rx = d["rx"] - prev["rx"]
        count = d["mode2_count"] - prev["mode2_count"]
        require(0 <= count <= rx and (rx != 1 or count == int(d["mode"] == 2)),
                "模式 2 计数与收帧不符")
    if (d["left"], d["right"]) == (2, 2):
        require(quiet(d), "双下仍有机构许可或输出")
    elif (d["left"], d["right"]) == (2, 3):
        # 允许观察单独的手动云台档，但不能把它算作双下停机，或算作视觉跟踪。
        require(d["gimbal_only"] and d["motion"] == 4 and not d["selected"]
                and d["functions"] in (0, 2), "手动云台档有其他来源或许可")
    else:
        require((d["left"], d["right"]) == (3, 3) and d["motion"] == 2,
                "出现非跟随档位，停止跟踪观察")


class Timeline:
    """采集和离线校验用同一套检查。时长用 MCU 的 tick 计算，不能用主机打印间隔。"""

    def __init__(self, passive, prior=None, *, standby=False, unloaded=False, record_only=False,
                 tracking_0212=False):
        require(not standby or (not passive and prior is None), "双下待命只读不得与运动记录合并")
        # 卸力核对只看双下，不接续上一次记录，也不能兼作严格 SAFE 或运动检查。
        require(not unloaded or (not standby and not passive and prior is None), "双下卸力检查必须独立进行")
        require(not record_only or (not passive and not standby and not unloaded and prior is None),
                "独立记录不得与验收或运动记录合并")
        require(not tracking_0212 or (passive and prior is not None), "新跟踪观察必须有前置记录")
        self.tracking_0212 = tracking_0212
        self.record_only = record_only
        self.unloaded = unloaded
        self.standby = standby
        self.passive = passive
        self.prior = prior
        self.prev = self.first = self.host_ns = self.span = None
        self.limit = WINDOW_MS
        self.stats = dict(passive=passive, standby=standby, rows=0, elapsed_ms=0, stop_row=None, last=None,
                          max_gap_ms=0, max_read_ms=0.0, max_delivery_ms=0.0,
                          rx_not_observed=0, unpaired=0, online_tx_drops=0,
                          selected=0, published=0, accepted=0, updated=0, wait_dm=0,
                          initial=0, held=0, paired=0, visual_pair=0, revoked=0, reference_updates=0)
        if tracking_0212:
            self.stats.update(tracking_0212=True, mode2_updates=0)
        if record_only:
            self.stats.update(record_only=True, safe_rows=0, ready_rows=0)
        if unloaded:
            # 只给新模式写入这些字段，仍可逐行复核以往的 SAFE 和 READY 记录。
            self.stats.update(unloaded=True, safe_rows=0, ready_rows=0, first_ready_ms=None)

    def _check_stopped(self, d, elapsed):
        """逐行核对停发和卸力。双下时从 SAFE 转入 READY 不会授予任何机构许可。"""
        first = self.first
        require(d["rx"] == first["rx"] and d["mode2_count"] == first["mode2_count"],
                "停发检查期间收到新输入")
        if self.record_only:
            # 只记录当时报告的状态。准备资格的取得、丢失不结束窗口，机构许可和新输入仍要单独查。
            require(quiet(d) and not d["cached"] and not d["online"] and not d["ref_count"],
                    "独立记录期间离开双下、出现输入或输出")
            self.stats["ready_rows" if d["state"] == 1 else "safe_rows"] += 1
        elif self.unloaded:
            # 两条路径都核对实体档位、无许可、无控制计算、无视觉缓存和无力矩更新。
            if idle(d):
                require(not self.stats["ready_rows"], "双下期间 READY 资格丢失，停止卸力检查")
                self.stats["safe_rows"] += 1
            else:
                require(standby_only(d), "双下卸力时档位、状态、输入或输出不符")
                if self.stats["first_ready_ms"] is None:
                    self.stats["first_ready_ms"] = elapsed  # 可能从首行起就已准备，并非手势开始时刻。
                self.stats["ready_rows"] += 1
        elif self.standby or self.tracking_0212:
            require(standby_only(d), "双下待命期间档位、许可或输入变化")
        else:
            # --idle 以及被动记录的首秒必须全程未准备。不能因双下没有许可就放宽。
            require(not standby_only(d), "双下 READY、无输出；严格前置要求全程 SAFE、未准备")
            require(idle(d), "前置期间不在 SAFE、收到输入或出现输出")
        require(abs(d["angle_deg"]) <= 8.0, "前置期间 pitch 离开水平附近")

    def add(self, d, start, end, now):
        """输入为按序的已验行，以及这一次块读取、交付的主机单调时刻。返回首个停试告警。"""
        s = self.stats
        if self.first is None:
            if self.prior is not None:
                _bridge(self.prior, d)
            s["first"] = self.first = d
            self.origin_ns = now
        first, prev = self.first, self.prev
        elapsed = d["tick"] - first["tick"]
        s.update(rows=s["rows"] + 1, elapsed_ms=elapsed, last=d)
        require(0 <= start <= end <= now and now - start <= 650_000_000, "读取区间无效或超时")
        s["max_read_ms"] = max(s["max_read_ms"], (end - start) / 1e6)
        if prev:
            # 同一块可包含多行，共用读取区间。跨块不允许时刻交叉或倒退。
            require(((start, end) == self.span or start >= self.span[1]) and
                    0 <= now - self.host_ns <= 650_000_000, "读取交付时标倒退或超时")
            s["max_delivery_ms"] = max(s["max_delivery_ms"], (now - self.host_ns) / 1e6)
            dt = d["tick"] - prev["tick"]
            require(d["seq"] == prev["seq"] + 1 and 0 < dt <= 25 and d["cycle"] > prev["cycle"],
                    "记录跳号、控制时标倒退或缺拍")
            # 更新标志变化时固件立即提交。因此两行之间未逐条保存的拍，必须与前一行状态相同。
            intermediate = d["cycle"] - prev["cycle"] - 1
            expected = intermediate * int(prev["updated"]) + int(d["updated"])
            require(d["ref_count"] == expected, "汇总的力矩拍数和控制周期不符")
            s["max_gap_ms"] = max(dt, s["max_gap_ms"])
            for key in ("rx", "mode2_count", "radio_seq", "imu_seq", "imu_ms", "crc_errors", "tx_drops"):
                require(d[key] >= prev[key], f"{key} 发生倒退或主控已重启")
            require(d["imu_seq"] > prev["imu_seq"] or
                    (dt <= 5 and d["imu_ms"] == prev["imu_ms"] and
                     d["angle_deg"] == prev["angle_deg"] and d["rate_dps"] == prev["rate_dps"]),
                    "姿态序号冻结或同序号值不同")
            s["rx_not_observed"] += max(0, d["rx"] - prev["rx"] - 1)
            if prev["online"] and d["online"]:
                s["online_tx_drops"] += d["tx_drops"] - prev["tx_drops"]
        # 主机读取区间不能充当控制时标。明显积压的数据也不能充当实时告警。
        require(abs(elapsed - (now - self.origin_ns) / 1e6) <= 500 + elapsed * 0.002, "时标偏离或积压")
        if prev is None or d["radio_seq"] != prev["radio_seq"]:
            self.radio_at = d["tick"]
        require(d["tick"] - self.radio_at <= 100, "遥控计数冻结")
        require(d["crc_errors"] == first["crc_errors"], "新增 SP 校验错误")
        if self.tracking_0212:
            _tracking_state(d, prev)
            if d["mode"] == 2 and d["visual_pair"]:
                s["mode2_updates"] += 1
        if not self.passive or elapsed < 1000:
            self._check_stopped(d, elapsed)
        elif not self.tracking_0212:
            # 视觉观察只覆盖双下和跟随档，不能把刚增加的遥控云台档算成视觉跟随。
            require((d["left"], d["right"]) in ((2, 2), (3, 3)) and d["motion"] in (0, 2),
                    "偏离允许观察的档位")
        for k in ("selected", "published", "accepted", "updated", "wait_dm", "initial", "held",
                  "paired", "visual_pair", "revoked"):
            s[k] += int(d[k])
        s["reference_updates"] += d["ref_count"]
        if (d["selected"] or d["published"] or d["calculated"]) and not d["paired"]:
            s["unpaired"] += 1
        self.prev, self.host_ns, self.span = d, now, (start, end)
        unsafe = d["mode2_count"] != first["mode2_count"] or (d["mode"] == 2 and d["cached"])
        # 旧版与普通入口见到模式 2 仍停试。专用入口已核对镜像，并逐行检查机构状态。
        if not self.tracking_0212 and unsafe and s["stop_row"] is None:
            s["stop_row"] = s["rows"]
            self.limit = max(WINDOW_MS, min(elapsed, WINDOW_MS) + TAIL_MS)
            return True
        return False

    def finish(self):
        """完整读取不等于完成视觉试验。被拒、撤销或只做初始化的行不能替代有效的跟随数据。"""
        s = self.stats
        require(s["elapsed_ms"] >= self.limit and self.prev, "窗口不完整")
        require(quiet(self.prev), "最后一行仍有输出、许可或档位不符")
        require(s["stop_row"] is None, "本轮出现禁火告警")
        require(not s["rx_not_observed"], "控制任务未逐帧看到所有新输入")
        require(not s["unpaired"] and not s["revoked"], "选择、发布、计算或驱动结果未配对")
        require(not s["online_tx_drops"], "在线期间回传提交有丢失")
        if self.record_only:
            return "recorded_only"  # 即使恰好全程 SAFE，也不能用作严格前置记录。
        if self.tracking_0212:
            require(s["mode2_updates"] > 0, "没有已配对的模式 2 跟踪更新")
            return "tracking_0212_complete"
        if self.passive:
            require(s["visual_pair"] > 0, "没有有效的视觉闭环更新，不可作为跟随样本")
            return "passive_complete"
        if self.unloaded:
            return "unloaded_ok"  # 哪怕恰好全程 SAFE，独立检查也不能转作严格前置。
        return "standby_ok" if self.standby else "idle_ok"


def collect(folder, channel, bid, *, passive=False, clock=time.perf_counter_ns, notify=_notice,
            pause=time.sleep, prior=None, elf_sha=None, standby=False, unloaded=False, record_only=False,
            tracking_0212=False):
    """原始行先于解码和结果写入独立文件。失败不重连、不写目标、不自动复测。"""
    if tracking_0212:
        _tracking_input(bid, elf_sha, prior)
    timeline = Timeline(passive, prior, standby=standby, unloaded=unloaded,
                        record_only=record_only, tracking_0212=tracking_0212)
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    status = timeline.stats
    status.update(build_id=bid, elf_sha256=elf_sha, reader_sha256=digest(__file__),
                  format_version=HEADER[1], outcome="failed", prior=prior, raw_rows=0, sample_rows=0)

    if standby:
        # 内存回放也能覆盖完整的 120 秒。标明来源，避免把测试数据作为下一次现场记录的依据。
        status["probe_read"] = type(channel) is Channel and clock is time.perf_counter_ns

    def save_block(rows, start, end):
        # 只用本机计数编号。不能依赖还没核查的 MCU 序号，也不能拿已解码行数当原始行数。
        first = status["raw_rows"] + 1
        utc = datetime.now(timezone.utc).isoformat()
        _write_rows(journal, (dict(idx=i, span_ns=[start, end], utc=utc, raw=row)
                              for i, row in enumerate(rows, first)))
        status["raw_rows"] += len(rows)  # 整块写出成功才计数。

    report_ms = 0
    started = last_seen = clock()
    with (folder / "raw.jsonl").open("x", encoding="utf8") as journal, \
            (folder / "samples.jsonl").open("x", encoding="utf8") as samples, \
            (folder / "events.jsonl").open("x", encoding="utf8") as events:
        try:
            while True:
                previous = timeline.prev["seq"] if timeline.prev else None
                for raw, start, end in channel.batch(previous, save_block=save_block):
                    i = status["rows"] + 1
                    now = clock()
                    record = dict(idx=i, span_ns=[start, end], delivery_ns=now, raw=raw,
                                  utc=datetime.now(timezone.utc).isoformat())
                    try:
                        seq = timeline.prev["seq"] + 1 if timeline.prev else (raw[0] if raw else 0)
                        d = decode(raw, seq)
                    except Stop as exc:
                        _line(events, dict(event="bad_row", **record, error=str(exc)))
                        raise
                    elapsed = d["tick"] - timeline.first["tick"] if timeline.first else 0
                    _line(samples, dict(**record, elapsed_ms=elapsed, d=d))
                    status["sample_rows"] += 1  # 解码后可能仍因状态或时序不符而停读。
                    require(now - last_seen <= 650_000_000, "链路停更")
                    last_seen = now
                    if timeline.add(d, start, end, now):
                        notify("STOP_TRIAL 发现模式 2：立即停发、失能并核实卸力。余下只保存停机过程。")
                        _line(events, dict(event="trial_stop", idx=i, elapsed_ms=elapsed))
                    if elapsed >= report_ms:
                        if tracking_0212 and elapsed >= 90000 and report_ms == 90000:
                            notify("记录还剩约 30 秒。请结束动作、停发并核实双下卸力，余下记录只观察。")
                        label = "AFTER_STOP" if status["stop_row"] else "READ_ONLY"
                        notify(f"{label} {elapsed / 1000:.2f}s, rows={i}, pitch={d['angle_deg']:.2f}°")
                        if tracking_0212:
                            notify(f"TRACK_0212 rx={d['rx']}, mode2={d['mode2_count']}, "
                                   f"paired2={status['mode2_updates']}, permits={d['functions']}")
                        report_ms += 10000
                now = clock()
                require(now - last_seen <= 650_000_000 and now - started <= 127_000_000_000, "无新数据或超时")
                if status["elapsed_ms"] >= timeline.limit:
                    break
                # 联测时每次新收帧都会写一行。减少批次之间的空等，不改变单次超时或每次允许读的字数。
                pause(0.002 if tracking_0212 else 0.035)
            require(status["raw_rows"] == status["sample_rows"] == status["rows"], "原始行与解码行数不符")
            status["outcome"] = timeline.finish()
            _line(events, dict(event="end", rows=status["rows"], result=status["outcome"]))
            return status
        except BaseException as exc:
            status["outcome"] = "failed"
            status["error"] = str(exc) or type(exc).__name__
            try:
                _line(events, dict(event="stop", idx=status["rows"], error=status["error"]))
            finally:
                # 事件文件写失败也要提示现场；只报告已经写出的行数。
                notify(f"STOP_NOW 停发并核实卸力；本轮终止，不重连：{status['error']}。"
                       f"原始 {status['raw_rows']} 行，解码 {status['sample_rows']} 行。")
            raise
        finally:
            status["ended_utc"] = datetime.now(timezone.utc).isoformat()
            for name in ("raw", "samples", "events"):
                status[name + "_sha256"] = digest(folder / (name + ".jsonl"))
            # 汇总写完整后才改名。进程中断时，--check-raw 仍可直接读已写出的完整行。
            pending = folder / "summary.json.tmp"
            pending.write_text(json.dumps(status, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8")
            pending.replace(folder / "summary.json")


def check_raw(folder):
    """只看本机文件。核对原始行能否还原，不要求本轮成功或存在解码文件。"""
    folder = Path(folder)
    path = folder / "raw.jsonl"
    require(path.is_file(), "该目录没有 raw.jsonl，旧记录请用原有离线检查")
    meta = folder / "summary.json"
    summary = json.loads(meta.read_bytes()) if meta.is_file() else {}
    report = dict(diagnostic_only=True, sealed=False, source_outcome=summary.get("outcome"),
                  source_error=summary.get("error"), raw_rows=0, sample_rows=None, raw_only_rows=None,
                  first_seq=None, last_seq=None, invalid_rows=0, sequence_breaks=0, truncated_tail=False)
    fingerprint = hashlib.sha256()
    previous = None
    with path.open("rb") as stream:
        for idx, line in enumerate(stream, 1):
            fingerprint.update(line)  # 散列要包括实际换行符，不能让 Windows 自动转换。
            if not line.endswith(b"\n"):
                report["truncated_tail"] = True  # 进程中断时只统计完整行，不猜测缺少的字。
                break
            row = json.loads(line)
            require(row["idx"] == idx, f"raw 第 {idx} 行编号不连续")
            report["raw_rows"] += 1
            words = row["raw"]
            try:
                # 逐行独立复核。某一槽首尾不符，不影响后续完整槽的统计。
                seq = words[0] if isinstance(words, list) and words else 0
                _check_words(words, seq)
            except Stop as exc:
                report["invalid_rows"] += 1
                report.setdefault("first_invalid", dict(idx=idx, reason=str(exc)))
                previous = None  # 坏行两侧无法直接比较序号。
                continue
            if report["first_seq"] is None:
                report["first_seq"] = seq
            if previous is not None and seq != previous + 1:
                report["sequence_breaks"] += 1
            previous = report["last_seq"] = seq
    report["raw_sha256"] = fingerprint.hexdigest()
    if summary:
        require(summary["format_version"] == HEADER[1] and summary["raw_sha256"] == report["raw_sha256"],
                "raw 版本或内容已变化")
        require(not report["truncated_tail"] and summary["raw_rows"] == report["raw_rows"],
                "raw 文件末行不完整或总行数不符")
        report["sealed"] = True  # 只说明与本次汇总相符，不说明行内状态、时序或运动合格。
        samples = folder / "samples.jsonl"
        if samples.is_file() and digest(samples) == summary["samples_sha256"]:
            # 解码文件缺失时仍能读原件，不能把未知的解码数当作零。
            with samples.open("rb") as stream:
                count = sum(1 for line in stream if line.endswith(b"\n"))
            require(count == summary["sample_rows"] <= report["raw_rows"], "解码行数不符")
            report.update(sample_rows=count, raw_only_rows=report["raw_rows"] - count)
    return report


def _sealed(folder):
    """校验原始文件，后续还要用记录中的原始字重算列值、事件和时序。"""
    summary = json.loads((folder / "summary.json").read_bytes())
    require(summary["format_version"] == HEADER[1], "记录版本不匹配")
    # 旧记录只有解码文件与事件。新版即使少了原始文件或散列也不能当作旧版通过。
    if ("raw_rows" in summary or "sample_rows" in summary or "raw_sha256" in summary
            or (folder / "raw.jsonl").exists()):
        raw = folder / "raw.jsonl"
        require(raw.is_file() and digest(raw) == summary.get("raw_sha256"), "raw 文件缺失或内容已变化")
    for name in ("samples", "events"):
        require(digest(folder / (name + ".jsonl")) == summary[name + "_sha256"], f"{name} 内容已变化")
    events = [json.loads(line) for line in (folder / "events.jsonl").read_bytes().splitlines()]
    return summary, events


def _replay(folder, summary):
    """把原始字重新送入采集时的检查器。既不信任汇总行数，也不用 PC 收到告警的时刻代替 MCU 时刻。"""
    tracking = summary.get("tracking_0212", False)
    if tracking:
        _tracking_input(summary["build_id"], summary["elf_sha256"], summary["prior"])
    timeline = Timeline(summary["passive"], summary["prior"], standby=summary["standby"], tracking_0212=tracking,
                        unloaded=summary.get("unloaded", False), record_only=summary.get("record_only", False))
    trigger = None
    tail = []
    journal = (folder / "raw.jsonl").open(encoding="utf8") if "raw_sha256" in summary else nullcontext()
    with journal as raw_file, (folder / "samples.jsonl").open(encoding="utf8") as samples:
        for idx, line in enumerate(samples, 1):
            row = json.loads(line)
            if raw_file is not None:
                # 完整验收要求两份文件逐行对应。中断后只收到、尚未解码的尾行另用 --check-raw 查。
                original = raw_file.readline()
                require(original.endswith("\n"), f"第 {idx} 行原始记录缺失或不完整")
                raw = json.loads(original)
                require(all(raw[k] == row[k] for k in ("idx", "span_ns", "raw")), f"第 {idx} 行与原始记录不符")
            seq = timeline.prev["seq"] + 1 if timeline.prev else row["raw"][0]
            d = decode(row["raw"], seq)
            require(row["idx"] == idx and d == row["d"], f"第 {idx} 行序号或派生列不符")
            stopped = timeline.add(d, *row["span_ns"], row["delivery_ns"])
            require(row["elapsed_ms"] == timeline.stats["elapsed_ms"], f"第 {idx} 行经过时间不符")
            if stopped:
                trigger = d
            elif trigger is not None:
                tail.append(d["angle_deg"])  # 只统计触发之后的姿态，不把触发点算进停机过程。
        if raw_file is not None:
            require(not raw_file.readline() and summary["raw_rows"] == summary["sample_rows"] == timeline.stats["rows"],
                    "原始行、解码行或汇总行数不符")
    require(all(summary[k] == v for k, v in timeline.stats.items()), "汇总与逐行记录不符")
    return timeline, trigger, tail


def audit(folder):
    """只接受完整合格的采集；禁火告警即使保留了尾段也不能进入正常分析。"""
    folder = Path(folder)
    summary, events = _sealed(folder)
    require(summary["outcome"] != "recorded_only", "独立记录已保存，请用 --check-raw 复核，不能用于验收或接入")
    require(summary["outcome"] in ("idle_ok", "standby_ok", "unloaded_ok", "passive_complete", "tracking_0212_complete"),
            "原始采集未通过：" + summary.get("error", "未完成"))
    timeline, _, _ = _replay(folder, summary)
    require(timeline.finish() == summary["outcome"], "采集结果不符")
    terminal = [dict(event="end", rows=summary["rows"], result=summary["outcome"])]
    require(events == terminal, "结束事件不符")
    return summary


def check_unloaded(folder):
    """从已复核的双下记录统计 SAFE 和 READY 行数。结果只描述当时的软件输出，不证明实物断电。"""
    result = audit(folder)  # 先重算每一行、时长、事件及摘要，不能只读首尾判断中间有无输出。
    outcome = result["outcome"]
    require(outcome in ("idle_ok", "standby_ok", "unloaded_ok") and not result["passive"]
            and result["prior"] is None, "只接受独立的双下记录，不能截取运动尾段")
    if outcome == "unloaded_ok":
        safe, ready = result["safe_rows"], result["ready_rows"]
        first_ready = result["first_ready_ms"]
    else:
        # 两种旧记录都要求全程同一状态。保持原始结果，不给旧记录补发其他凭证。
        ready = result["rows"] if outcome == "standby_ok" else 0
        safe = result["rows"] - ready
        first_ready = 0 if ready else None
    return dict(diagnostic_only=True, source_outcome=outcome, software_unloaded=True,
                rows=result["rows"], elapsed_ms=result["elapsed_ms"], safe_rows=safe,
                ready_rows=ready, first_ready_ms=first_ready, ended_utc=result["ended_utc"],
                build_id=result["build_id"], samples_sha256=result["samples_sha256"])


def check_stop_tail(folder):
    """只核实告警后的观察窗口。结果保留 failed，不能用作接入凭证或跟随验收。"""
    folder = Path(folder)
    summary, events = _sealed(folder)
    require(summary["outcome"] == "failed" and summary["passive"] and summary["stop_row"],
            "这不是因禁火告警停试的被动记录")
    timeline, trigger, tail = _replay(folder, summary)
    s = timeline.stats
    require(trigger and tail and s["elapsed_ms"] >= timeline.limit, "没有完整的告警后记录")
    stop_ms = trigger["tick"] - timeline.first["tick"]
    expected = [dict(event="trial_stop", idx=s["stop_row"], elapsed_ms=stop_ms),
                dict(event="stop", idx=s["rows"], error=summary["error"])]
    require(events == expected, "停试事件与逐行记录不符")
    require(timeline.prev["tick"] - trigger["tick"] >= TAIL_MS, "停机窗口不足")
    return dict(outcome="failed", diagnostic_only=True, reason=summary["error"],
                trigger_ms=stop_ms, trigger_deg=trigger["angle_deg"], tail_rows=len(tail),
                tail_ms=timeline.prev["tick"] - trigger["tick"], min_deg=min(tail), max_deg=max(tail),
                last_deg=tail[-1], last_quiet=quiet(timeline.prev), samples_sha256=summary["samples_sha256"])


def tracking_image(info):
    """先用 installed 核对当前 ELF，再核对发布时登记的固件版本和机构选择。"""
    m = json.loads((APP.parent / "manifest.json").read_bytes())
    flash = m["last_flash"]
    require(info["build_id"] == m["build_id"] == flash["build_id"] == TRACK_ID and
            info["sha256"] == flash["elf_sha256"] == TRACK_ELF and
            m["ticket"] == "MC02-0212" and m["build_role"] == "integrated_trk" and
            m["flashed"] is True and flash["reset"] is True and flash["verified"] is True and
            flash["openocd_exit_code"] == 0 and
            all(m["shooter"].get(k) is False for k in ("compiled", "manual_enabled", "vision_enabled")) and
            all(m["downlink"].get(k) == "tracking-only" for k in ("mode_1", "mode_2")),
            "不是已烧录并核验的 MC02-0212 只跟踪清单")


def _standby_row(result, info):
    """独立核对双下 READY，无收帧和输出；不把此结果当成旧版的 SAFE。"""
    age = datetime.now(timezone.utc) - datetime.fromisoformat(result["ended_utc"])
    require(result["outcome"] == "standby_ok" and result["standby"] and not result["passive"]
            and not result["prior"] and result.get("raw_rows") == result["rows"]
            and result["build_id"] == info["build_id"] and result["elf_sha256"] == info["sha256"]
            and result["reader_sha256"] == digest(__file__) and 0 <= age.total_seconds() <= 1800,
            "需要 30 分钟内同一镜像和采集器的完整双下 READY 记录")
    _tracking_input(info["build_id"], info["sha256"], result["last"])
    return result["last"]


def previous_tracking(folder, info):
    """离线复核一段完整记录。单元测试也走这条路径，现场还要检查数据来源。"""
    return _standby_row(audit(folder), info)


def site_standby(folder, info):
    """接入前只认最近一次探针实测。若后来有停读或中断，不能退回之前通过的记录。"""
    parent = (ROOT / "build" / "sentry-pitch").resolve()
    folder = Path(folder).resolve()
    require(folder.parent == parent and folder.is_dir(), "只接受本机最近一次采集目录")
    result = audit(folder)
    require(result.get("probe_read") is True, "缺少探针实测来源，模拟或旧记录仅可离线复核")
    # 目录名采用固定宽度的 UTC 时刻。即使新一轮只留下空目录，也不能再用本轮结果。
    names = (p.name for p in parent.glob("????????T??????-??????Z") if p.is_dir())
    require(folder.name == max(names, default=""), "这不是最近一次采集，不能跳过较新的记录")
    return _standby_row(result, info)


def previous_idle(folder, info):
    """不把别的版本、模拟目录或中断会话作为本次接入依据。只读验收不授予运动许可。"""
    result = audit(folder)
    # 双下可以已经撤销全部许可，但此前的 READY 资格仍在。不要把这类拒绝报成输出异常。
    require(result["outcome"] != "standby_ok", "记录为双下 READY、无输出；严格前置要求全程 SAFE、未准备")
    require(result["outcome"] != "unloaded_ok", "独立卸力检查不能替代全程 SAFE、未准备的严格前置记录")
    age = datetime.now(timezone.utc) - datetime.fromisoformat(result["ended_utc"])
    require(result["outcome"] == "idle_ok" and not result["passive"] and not result["prior"]
            and result["build_id"] == info["build_id"] and result["elf_sha256"] == info["sha256"]
            and result["reader_sha256"] == digest(__file__) and 0 <= age.total_seconds() <= 1800,
            "需要 30 分钟内同版固件、同版采集器的完整 SAFE 未准备记录")
    return result["last"]


def main():
    """仅连接现场人员已启动的本机只读服务。没有启动任何硬件或控制程序的入口。"""
    # 文件检查和现场模式只认完整选项，避免缩写意外选中探针。
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    option = parser.add_mutually_exclusive_group(required=True)
    option.add_argument("--check-elf", type=Path, help="只查本机 ELF，不接探针")
    option.add_argument("--check-raw", type=Path, help="离线检查已收到的原始行，支持失败或中断目录，不作验收")
    option.add_argument("--check-recording", type=Path, help="逐行复核已结束的采集，不连接设备")
    option.add_argument("--check-unloaded", type=Path, help="离线核对双下软件卸力，分别统计 SAFE 和 READY，不作接入凭证")
    option.add_argument("--check-stop-tail", type=Path, help="只读核实告警后的姿态范围；试验仍为失败")
    option.add_argument("--record-only", action="store_true", help="120 秒双下停发只读，记录 SAFE/READY 变化，不作验收")
    option.add_argument("--unloaded", action="store_true", help="120 秒双下卸力检查，允许 SAFE 转 READY，始终不许有输出")
    option.add_argument("--idle", action="store_true", help="120 秒双下、SAFE 且未准备，收到 READY 即不通过")
    option.add_argument("--standby", action="store_true", help="120 秒双下 READY、停发、无输出，仅供独立检查")
    option.add_argument("--passive-after", type=Path, help="仅接受严格 --idle 记录；仍须另行核对现场和禁火")
    option.add_argument("--track-0212-after", type=Path, help="仅 MC02-0212：接续同版双下待命检查，只读观察跟踪")
    args = parser.parse_args()
    if args.check_elf:
        print(json.dumps(layout(args.check_elf), indent=2))
        return
    if args.check_raw:
        print(json.dumps(check_raw(args.check_raw), indent=2, ensure_ascii=False))
        return
    if args.check_recording:
        result = audit(args.check_recording)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return
    if args.check_unloaded:
        print(json.dumps(check_unloaded(args.check_unloaded), indent=2, ensure_ascii=False))
        return
    if args.check_stop_tail:
        print(json.dumps(check_stop_tail(args.check_stop_tail), indent=2, ensure_ascii=False))
        return
    info = installed()
    tracking = args.track_0212_after is not None
    if tracking:
        tracking_image(info)
        prior = site_standby(args.track_0212_after, info)
    else:
        prior = previous_idle(args.passive_after, info) if args.passive_after else None
    folder = ROOT / "build" / "sentry-pitch" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S-%fZ")
    _notice("只读目录：" + str(folder))
    with Channel(info) as channel:
        result = collect(folder, channel, info["build_id"], passive=tracking or bool(args.passive_after),
                         prior=prior, elf_sha=info["sha256"], standby=args.standby, unloaded=args.unloaded,
                         record_only=args.record_only, tracking_0212=tracking)
    if args.record_only:
        _notice(f"独立记录：SAFE {result['safe_rows']} 行，READY {result['ready_rows']} 行，不作验收。")
    if args.unloaded or args.standby:
        _notice("双下软件卸力检查通过；不证明电机物理断电，不是严格 SAFE 前置记录。")
    _notice(f"{result['outcome']}: {result['rows']} 行，{result['elapsed_ms']} ms")


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, IndexError, TypeError, ValueError, Stop, live.ProbeIOError, struct.error) as error:
        raise SystemExit(f"记录未通过，不自动重连：{error}") from error
