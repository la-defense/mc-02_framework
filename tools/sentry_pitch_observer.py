"""哨兵 pitch 只读记录：把停止试验的通知与保存数据的终点分开。

record_window 只接收已核对身份的读取函数，不连接设备、不发送指令。
看到禁火请求时立即要求现场停机。后续读数只作取证，不能恢复试验。
"""

import datetime
import json
import time
from pathlib import Path


WINDOW_NS = 120_000_000_000  # 从第一行角度读数的中点计时。
TAIL_NS = 5_000_000_000  # 临近结束首次告警时，给停机过程留出五秒。
START_ROWS = 5


class TrialStopped(RuntimeError):
    """试验未通过；外层不得继续验收、自动复测或补读。"""


def _notice(text):
    print(text, flush=True)


def _utc():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def _line(stream, item):
    """每行立刻交给文件系统，出错时前面的完整行仍可使用。"""
    stream.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n")
    stream.flush()


def _hard_check(d, tick):
    """沿用旧记录器的停读条件，告警后也逐行检查。"""
    if d["tick"] <= tick or d["end"] < d["tick"]:
        raise TrialStopped("MCU 时钟异常")
    if d["fault"]:
        raise TrialStopped("主控故障")
    if d["shoot"] or d["loader"]:
        raise TrialStopped("出现遥控发射请求或非零拨弹参考")
    if d["motion"] == 3:
        raise TrialStopped("意外进入旋转档")
    if not abs(d["torque"]) < 3.601:
        raise TrialStopped("力矩参考越界")


def _moving(d):
    """运动许可尚未撤销时，不能宣告试验正常结束。"""
    return any(d[k] for k in ("on", "func", "motion", "vis", "torque"))


def record_window(directory, read_sample, *, initial_tick, initial_rx, notify=_notice):
    """记录一轮。读取函数返回原始量、解码结果及逐字段主机纳秒时间区间。

    目录由原只读入口为本次新建。原始数据和事件逐行写入；正常完成返回统计。
    试验触发禁火检查后，即便最后已失能，仍抛出 TrialStopped。读取异常原样抛出。
    """
    folder = Path(directory)
    state = dict(start_ns=time.perf_counter_ns(), origin_ns=None, rows=0, elapsed=0.0,
                 active=0, visual=0, stop_row=None, tail_rows=0, last=None, result="reading")
    tick = initial_tick
    previous = None
    deadline = WINDOW_NS
    last_report = None

    def save(*names):
        """状态文件可替换；原始数据和事件文件只允许新建。"""
        state["utc"] = _utc()
        text = json.dumps(state, ensure_ascii=False, allow_nan=False, indent=2)
        for name in names:
            temp = folder / (name + ".tmp")
            temp.write_text(text + "\n", encoding="utf-8")
            temp.replace(folder / (name + ".json"))

    def event(name, reason):
        _line(events, dict(event=name, row=state["rows"], elapsed=state["elapsed"],
                           utc=_utc(), reason=reason))

    with (folder / "samples.jsonl").open("x", encoding="utf-8") as samples, \
            (folder / "events.jsonl").open("x", encoding="utf-8") as events:
        try:
            while True:
                raw, d, spans = read_sample()  # 读取出错直接结束，本轮不重试。
                start, end = spans["angle_rate"]
                middle = (start + end) // 2  # 角度读取区间的中点，沿用旧记录的时标。
                if end < start or (previous is not None and middle <= previous):
                    raise TrialStopped("主机采样时钟异常")
                previous = middle
                if state["origin_ns"] is None:
                    state["origin_ns"] = middle  # 停发、切源和失能均不重新计时。
                elapsed = middle - state["origin_ns"]
                row = state["rows"] + 1
                # 两次计数不同，说明缓存可能跨帧。仍报警，但不能说这一帧已经执行。
                rx_after = d.get("rx_after", d["rx"])
                changed = d["rx"] != initial_rx or rx_after != initial_rx
                cached = changed and d["rx_mode"] == 2
                selected = d["mode"] == 2
                first_stop = state["stop_row"] is None and (cached or selected)
                phase = "after_stop" if state["stop_row"] is not None else "watch"
                if first_stop:
                    phase = "stop"
                _line(samples, dict(idx=row, elapsed=elapsed / 1e9, raw=raw, d=d, span_ns=spans,
                                    read_done_utc=_utc(), phase=phase,
                                    rx_changed_during_read=d["rx"] != rx_after))
                state.update(rows=row, elapsed=elapsed / 1e9, last=d)
                state["active"] += int(bool(d["on"]))
                state["visual"] += int(bool(d["on"] and d["vis"]))

                if first_stop:
                    state["stop_row"] = row  # 只记第一次，模式恢复也不解除停机要求。
                    reason = "接管模式为 2" if selected else "接收缓存出现模式 2"
                    notify("STOP_TRIAL " + reason + "：立即停发、失能、核实卸力。不要等记录结束。")
                    event("trial_stop", reason)
                    # 重复告警不能无限延长窗口，正常情况下最长到第 125 秒。
                    deadline = max(WINDOW_NS, min(elapsed, WINDOW_NS) + TAIL_NS)
                    state["result"] = "after_stop"
                    state["deadline_s"] = deadline / 1e9
                    last_report = elapsed  # 本行不再输出普通进度，保留紧急停机提示。
                    save("live")
                if state["stop_row"] is not None:
                    state["tail_rows"] = row - state["stop_row"]
                _hard_check(d, tick)
                tick = d["tick"]
                if row <= START_ROWS and (changed or selected or _moving(d)):
                    raise TrialStopped("前五行预检发生变化")

                if row == START_ROWS or (last_report is not None and elapsed - last_report >= 2_000_000_000):
                    last_report = elapsed
                    name = "CAPTURE_READY" if row == START_ROWS else "STATUS"
                    if state["stop_row"] is not None:
                        name = "AFTER_STOP 保持停发和失能"
                    save("live")
                    notify(f"{name} {elapsed / 1e9:.2f}s #{row} on={d['on']} rx={d['rx']} "
                           f"vis={d['vis']} goal/act/T={d['goal']:.2f}/{d['angle']:.2f}/{d['torque']:.2f}")
                if elapsed >= deadline:
                    break

            if state["rows"] < START_ROWS or _moving(d):
                raise TrialStopped("结束时预检不足或仍有运动许可")
            state["result"] = "trial_stopped" if state["stop_row"] is not None else "recorded"
            event("end", state["result"])
        except BaseException as exc:
            state["result"] = "aborted"
            state["error"] = f"{type(exc).__name__}: {exc}"
            notify("STOP_NOW 立即停发、失能，停止读数：" + state["error"])
            event("abort", state["error"])
            raise
        finally:
            save("summary", "live")

    if state["stop_row"] is not None:
        raise TrialStopped(f"禁火检查未通过；其后保存了 {state['tail_rows']} 行，保持停机")
    return state
