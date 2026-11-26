"""上肢 5 关节 CAN FD 工具（Windows + 禾华盛 USB CAN FD 分析盒，仅标准库）。

子命令：
  scan     列出分析盒通道和设备信息。不初始化 CAN、不发任何帧。
  monitor  标定监视。以 --rate 发送 0x301，各关节 P_ref 跟随实测位置、V_ff=PWM_ff=0；
           实时显示编码器值、关节角、本次累计角度及其最小/最大值、速度、PI 误差/积分。
           按 s 把当前各关节读数记成一条快照（logs/calib_snapshots.csv），r 重置最小/最大，q 退出。
           只在断开电机电源 VM 时用手转关节。
  bench    通信基准。按若干频率发送全零 0x301，统计 PC 发送调用耗时、总线上实际发送周期、
           各关节回包延迟和丢包、分析盒到 PC 的交付延迟、PC 端往返延迟。
  sniff    静默监听（分析盒不应答、不发送）。按 ID 统计帧率和最大间隔，Linux 主控接管总线时当总线示波器用。

例：
  python arm_tool.py scan
  python arm_tool.py monitor --rate 100
  python arm_tool.py bench --rates 100,200,400,800,1000 --seconds 3
  python arm_tool.py sniff --seconds 10

每次 monitor / bench 之前给 MCU 断电重启：MCU 的位置零点是"上电后收到的第一帧 0x301"。
"""

from __future__ import annotations

import argparse
import bisect
import contextlib
import csv
import ctypes
import math
import os
import struct
import sys
import threading
import time
import unicodedata
from datetime import datetime
from pathlib import Path

import arm_protocol as proto
import hcanbus as hc

LOG_DIR = Path(__file__).resolve().parent.parent / "logs"
MSG_STRUCT = struct.Struct("<II8B64s")   # 与 hcanbus.CanFDMsg 布局一致，80 字节
HW_WRAP = 1 << 32


# ---------------------------------------------------------------- 通用工具

def percentile(values: list[float], p: float) -> float:
    if not values:
        return math.nan
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, math.ceil(p * len(ordered)) - 1))
    return ordered[index]


def stats_text(values_ms: list[float]) -> str:
    if not values_ms:
        return "无数据"
    return (f"p50={percentile(values_ms, 0.5):.3f} p99={percentile(values_ms, 0.99):.3f} "
            f"max={max(values_ms):.3f} ms")


@contextlib.contextmanager
def windows_timer_resolution():
    """执行期间把 Windows 定时器粒度提到 1 ms。"""
    winmm = None
    if os.name == "nt":
        try:
            winmm = ctypes.WinDLL("winmm")
            winmm.timeBeginPeriod(1)
        except OSError:
            winmm = None
    try:
        yield
    finally:
        if winmm is not None:
            winmm.timeEndPeriod(1)


def raise_process_priority() -> None:
    if os.name == "nt":
        kernel32 = ctypes.windll.kernel32
        kernel32.SetPriorityClass(kernel32.GetCurrentProcess(), 0x80)  # HIGH_PRIORITY_CLASS


def wait_until(deadline: float) -> None:
    """粗睡眠 + 最后约 1.5 ms 自旋，保证亚毫秒级的发送时刻。"""
    while True:
        remaining = deadline - time.perf_counter()
        if remaining <= 0.0:
            return
        if remaining > 0.002:
            time.sleep(remaining - 0.0015)


def enable_vt_mode() -> None:
    if os.name == "nt":
        kernel32 = ctypes.windll.kernel32
        handle = kernel32.GetStdHandle(-11)
        mode = ctypes.c_uint32()
        if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
            kernel32.SetConsoleMode(handle, mode.value | 0x0004)


def display_width(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in "WF" else 1 for ch in text)


def pad(text: str, width: int, right: bool = False) -> str:
    gap = " " * max(0, width - display_width(text))
    return gap + text if right else text + gap


def confirm(lines: list[str], assume_yes: bool) -> None:
    print("\n".join(lines))
    if assume_yes:
        return
    if input("确认后输入 yes 继续：").strip().lower() != "yes":
        raise SystemExit("已取消，没有发送任何帧。")


def open_bus(args, silent: bool = False):
    if args.fake:
        return FakeBus()
    bus = hc.HCanFD(
        channel=args.channel,
        nominal_baud=args.nominal_baud,
        data_baud=args.data_baud,
        termination=not args.no_termination,
        silent=silent,
    )
    print(f"通道 {args.channel} 已打开：{bus.timing_text()}")
    return bus


def unwrap_hw(values: list[int]) -> list[int]:
    """分析盒硬件时间戳是 uint32 微秒（约 71 分钟回绕），按到达顺序展开成单调值。"""
    out, offset, last = [], 0, None
    for v in values:
        if last is not None and v + offset < last - HW_WRAP // 2:
            offset += HW_WRAP
        last = v + offset
        out.append(last)
    return out


# ---------------------------------------------------------------- 离线自测用的假总线

class FakeBus:
    """不接硬件时模拟：本机发送回传 + 5 个 MCU 回包，用于检查本工具自身。"""

    def __init__(self):
        self.joints = proto.load_joints()
        self.t0 = time.perf_counter()
        self.pending: list[tuple[float, tuple]] = []
        self.lock = threading.Condition()
        self.angle = {j.reply_id: 1000 * (i + 1) for i, j in enumerate(self.joints)}

    def timing_text(self) -> str:
        return "假总线（--fake）"

    def status_text(self) -> str:
        return "假总线"

    def transmit(self, msg_ptr, count, timeout_ms=100) -> int:
        now = time.perf_counter()
        hw = int((now - self.t0) * 1e6) + 300           # 假设 300 us 后上总线
        frames = [(now + 0.0012, (proto.COMMAND_ID, hw, hc.FRAME_TX | 0x0C, 15, b""))]
        for k, j in enumerate(self.joints):
            if j.reply_id == 0x402:      # 模拟手动标定：每 3 s 用 1 s 转 15°，再停 2 s
                cyc, ph = divmod(now - self.t0, 3.0)
                self.angle[j.reply_id] = int(2000 + 1365 * (cyc + min(ph, 1.0))) % proto.ENCODER_COUNTS
            else:
                self.angle[j.reply_id] = (self.angle[j.reply_id] + 3 * (k + 1)) % proto.ENCODER_COUNTS
            data = struct.pack("<4h", self.angle[j.reply_id], 37 * (k + 1), k, -k)
            reply_hw = hw + 190 + 70 * (k + 1)
            frames.append((now + 0.0015 + 0.00007 * k, (j.reply_id, reply_hw, 0x0C, 9, data)))
        with self.lock:
            self.pending.extend(frames)
            self.lock.notify_all()
        time.sleep(0.0002)
        return count

    def receive(self, buf, max_items, timeout_ms) -> int:
        deadline = time.perf_counter() + timeout_ms / 1000.0
        with self.lock:
            while True:
                now = time.perf_counter()
                ready = [f for f in self.pending if f[0] <= now][:max_items]
                if ready or now >= deadline:
                    break
                self.lock.wait(min(0.0005, max(0.0, deadline - now)))
            for i, (_, (can_id, hw, ftype, dlc, data)) in enumerate(ready):
                buf[i].ID, buf[i].TimeStamp, buf[i].FrameType, buf[i].DLC = can_id, hw, ftype, dlc
                ctypes.memmove(buf[i].Data, data, len(data))
            self.pending = [f for f in self.pending if f[0] > now or f not in ready]
        return len(ready)

    def close(self) -> None:
        pass


# ---------------------------------------------------------------- scan

def cmd_scan(args) -> int:
    devices = hc.scan()
    if not devices:
        print("没有扫描到 USB CAN 设备。")
        return 1
    for d in devices:
        kind = {0: "CAN", 1: "CANFD", 2: "LIN"}.get(d.get("type"), str(d.get("type")))
        if "error" in d:
            print(f"通道 {d['channel']} [{kind}]：{d['error']}")
        else:
            print(f"通道 {d['channel']} [{kind}] 型号={d.get('HW_Type', '?')} 序列号={d.get('HW_Ser', '?')} "
                  f"硬件={d.get('HW_Ver', '?')} 固件={d.get('FW_Ver', '?')} 日期={d.get('MF_Date', '?')}")
    return 0


# ---------------------------------------------------------------- monitor

STILL_TOL = 60            # count：位置在这个范围内不动，就算"停住"（编码器静止噪声峰峰约 100 count）


class JointState:
    def __init__(self, joint: proto.Joint):
        self.joint = joint
        self.unwrap: proto.Unwrapper | None = None
        self.fb: proto.Feedback | None = None
        self.count = 0
        self.last_host_t: float | None = None
        self.min_pos: int | None = None
        self.max_pos: int | None = None
        self.anchor: int | None = None       # 静止判定的参考位置
        self.still_since = 0.0

    def update(self, fb: proto.Feedback, host_t: float) -> None:
        if self.unwrap is None:
            self.unwrap = proto.Unwrapper(fb.angle_raw)
        pos = self.unwrap.update(fb.angle_raw)
        self.min_pos = pos if self.min_pos is None else min(self.min_pos, pos)
        self.max_pos = pos if self.max_pos is None else max(self.max_pos, pos)
        if self.anchor is None or abs(pos - self.anchor) > STILL_TOL:
            self.anchor, self.still_since = pos, host_t
        self.fb = fb
        self.count += 1
        self.last_host_t = host_t

    def still_for(self, now: float) -> float:
        return 0.0 if self.fb is None else now - self.still_since

    def follow_ref(self) -> int:
        """P_ref 跟随实测累计位置；还没收到回包时为 0（保持在会话零点）。"""
        if self.unwrap is None:
            return 0
        return proto.clamp_int16(self.unwrap.position)


def render_monitor(states, bus, rate_hz, elapsed, rates, tx_fail, message) -> str:
    head = (f"上肢标定监视  发送 {rate_hz:g} Hz  已运行 {elapsed:6.1f} s  发送失败 {tx_fail}  "
            f"总线：{bus.status_text()}")
    keys = "[s] 记录快照   [r] 重置最小/最大   [q] 退出" + (f"    {message}" if message else "")
    cols = [("关节", 8), ("ID", 6), ("回包Hz", 7), ("编码器raw", 16), ("单圈角°", 9), ("累计Δ°", 9),
            ("最小Δ°", 9), ("最大Δ°", 9), ("速度°/s", 9), ("PI误差", 7), ("积分", 6)]
    lines = [head, keys, "", " ".join(pad(name, w) for name, w in cols)]
    now = time.perf_counter()
    for st in states:
        j = st.joint
        row = [pad(j.label, 8), pad(f"0x{j.reply_id:03X}", 6), pad(f"{rates.get(j.reply_id, 0.0):.1f}", 7)]
        if st.fb is None:
            row.append("等待首帧回包")
        else:
            stale = st.last_host_t is None or now - st.last_host_t > 0.5
            pos = st.unwrap.position
            over = "!" if abs(pos) > proto.INT16_MAX else ""
            row += [
                pad(f"{st.fb.angle_raw:5d} (0x{st.fb.angle_raw:04X})", 16),
                pad(f"{j.counts_to_deg(st.fb.angle_raw):8.2f}", 9),
                pad(f"{j.counts_to_deg(pos):+8.2f}{over}", 9),
                pad(f"{j.counts_to_deg(st.min_pos):+8.2f}", 9),
                pad(f"{j.counts_to_deg(st.max_pos):+8.2f}", 9),
                pad(f"{j.speed_raw_to_dps(st.fb.speed_raw):+8.1f}", 9),
                pad(f"{st.fb.pi_error:6d}", 7),
                pad(f"{st.fb.pi_integral:5d}", 6),
            ]
            if stale:
                row.append(" ← 超过 0.5 s 没有回包")
        lines.append(" ".join(row))
    lines += ["",
              "单圈角：编码器值换算成关节角；肩滚转 3:1，单圈角只在 0~120° 内循环。",
              "累计Δ°：从本次第一帧回包开始的累计转角；'!' 表示超出 int16，P_ref 已被钳位。"]
    return "\n".join("\x1b[K" + line for line in lines) + "\x1b[J"


def cmd_monitor(args) -> int:
    joints = proto.load_joints(args.joints)
    confirm([
        f"monitor 会以 {args.rate:g} Hz 发送 0x301，5 个 MCU 将从 STOP 进入闭环。",
        "各关节 P_ref 跟随实测位置（不会把关节拉回起点），V_ff = PWM_ff = 0。",
        "  · 用手转关节标定前，先断开电机电源 VM（MCU 逻辑电保持）；VM 有电时不要手扳关节。",
        "  · 运行前给 MCU 断电重启；标定结束、给 VM 上电之前，再给 MCU 断电重启一次。",
    ], args.yes)

    states = [JointState(j) for j in joints]
    by_id = {st.joint.reply_id: st for st in states}
    lock = threading.Lock()
    stop = threading.Event()
    counters = {"other": 0, "short": 0}
    LOG_DIR.mkdir(exist_ok=True)
    log_file = None
    log_writer = None
    if args.log:
        log_path = LOG_DIR / f"monitor_{datetime.now():%Y%m%d_%H%M%S}.csv"
        log_file = open(log_path, "w", newline="", encoding="utf-8")
        log_writer = csv.writer(log_file)
        log_writer.writerow(["host_s", "hw_us", "id", "angle_raw", "speed_raw", "pi_error", "pi_integral"])
        print(f"逐帧日志：{log_path}")

    bus = open_bus(args)

    def rx_loop():
        buf = (hc.CanFDMsg * 256)()
        while not stop.is_set():
            n = bus.receive(buf, 256, 20)
            if n <= 0:
                continue
            host_t = time.perf_counter()
            with lock:
                for i in range(n):
                    m = buf[i]
                    if m.FrameType & hc.FRAME_TX:
                        continue
                    st = by_id.get(m.ID)
                    if st is None:
                        counters["other"] += 1
                        continue
                    if hc.DLC_TO_LEN[m.DLC & 0x0F] < proto.FEEDBACK_MIN_LEN:
                        counters["short"] += 1
                        continue
                    fb = proto.decode_feedback(bytes(m.Data[:proto.FEEDBACK_MIN_LEN]))
                    st.update(fb, host_t)
                    if log_writer:
                        log_writer.writerow([f"{host_t:.6f}", m.TimeStamp, f"0x{m.ID:03X}", fb.angle_raw,
                                             fb.speed_raw, fb.pi_error, fb.pi_integral])

    rx_thread = threading.Thread(target=rx_loop, daemon=True)
    rx_thread.start()

    msg = hc.make_fd_message(proto.COMMAND_ID, bytes(proto.COMMAND_LEN))
    period = 1.0 / args.rate
    t_start = time.perf_counter()
    next_t = t_start
    next_draw = t_start
    last_counts = {st.joint.reply_id: 0 for st in states}
    last_draw_t = t_start
    rates: dict[int, float] = {}
    tx_fail = 0
    message = ""
    snapshot_id = 0
    snap_path = LOG_DIR / f"calib_snapshots_{datetime.now():%Y%m%d_%H%M%S}.csv"
    stop_file = LOG_DIR / "monitor.stop"
    stop_file.unlink(missing_ok=True)
    auto = by_id.get(args.auto_snapshot) if args.auto_snapshot is not None else None
    if args.auto_snapshot is not None and auto is None:
        raise SystemExit(f"--auto-snapshot 0x{args.auto_snapshot:03X} 不在关节表里")
    last_snap_pos: int | None = None
    min_step = None if auto is None else args.min_step_deg / auto.joint.deg_per_count
    print(f"快照文件：{snap_path}")
    if auto is not None:
        print(f"自动快照：{auto.joint.label} 0x{auto.joint.reply_id:03X} 静止 {args.hold:g} s 且离上一条 ≥ "
              f"{args.min_step_deg:g}° 时自动记录；创建 {stop_file} 可让程序正常退出。", flush=True)
    if not args.headless:
        enable_vt_mode()
        print("\x1b[2J", end="")

    try:
        import msvcrt
    except ImportError:
        msvcrt = None

    t_stop = t_start + args.seconds if args.seconds > 0 else math.inf
    try:
        with windows_timer_resolution():
            while time.perf_counter() < t_stop:
                with lock:
                    commands = {st.joint.slot: (st.follow_ref(), 0, 0) for st in states}
                ctypes.memmove(msg.Data, proto.encode_command(commands), proto.COMMAND_LEN)
                if bus.transmit(ctypes.byref(msg), 1, 100) != 1:
                    tx_fail += 1

                now = time.perf_counter()
                if msvcrt is not None and msvcrt.kbhit():
                    key = msvcrt.getwch().lower()
                    if key == "q":
                        break
                    if key == "r":
                        with lock:
                            for st in states:
                                if st.unwrap is not None:
                                    st.min_pos = st.max_pos = st.unwrap.position
                        message = "已重置最小/最大"
                    if key == "s":
                        snapshot_id += 1
                        write_snapshot(states, lock, snapshot_id, snap_path, "manual")
                        message = f"已记录快照 #{snapshot_id} → {snap_path}"

                if auto is not None:
                    with lock:
                        pos = auto.unwrap.position if auto.unwrap is not None else None
                        ready = pos is not None and auto.still_for(now) >= args.hold
                    if ready and (last_snap_pos is None or abs(pos - last_snap_pos) >= min_step):
                        snapshot_id += 1
                        write_snapshot(states, lock, snapshot_id, snap_path, "auto")
                        last_snap_pos = pos
                        message = (f"自动快照 #{snapshot_id}：{auto.joint.label} raw={auto.fb.angle_raw} "
                                   f"累计 {auto.joint.counts_to_deg(pos):+.1f}°")
                        if args.headless:
                            print(f"[{now - t_start:7.1f}s] {message}", flush=True)

                if stop_file.exists():
                    stop_file.unlink(missing_ok=True)
                    break

                if now >= next_draw:
                    dt = now - last_draw_t
                    with lock:
                        for st in states:
                            rates[st.joint.reply_id] = (st.count - last_counts[st.joint.reply_id]) / dt
                            last_counts[st.joint.reply_id] = st.count
                        if args.headless:
                            parts = []
                            for st in states:
                                if st.fb is None:
                                    parts.append(f"{st.joint.label}:无回包")
                                else:
                                    parts.append(f"{st.joint.label}:raw={st.fb.angle_raw}"
                                                 f"({st.joint.counts_to_deg(st.unwrap.position):+.1f}°)")
                            screen = (f"[{now - t_start:7.1f}s] 快照 {snapshot_id} 条 | " + " ".join(parts)
                                      + f" | 发送失败 {tx_fail} | {bus.status_text()}")
                        else:
                            screen = render_monitor(states, bus, args.rate, now - t_start, rates, tx_fail, message)
                    if args.headless:
                        print(screen, flush=True)
                    else:
                        print("\x1b[H" + screen, end="", flush=True)
                    last_draw_t = now
                    next_draw = now + (3.0 if args.headless else 0.2)

                next_t += period
                if time.perf_counter() > next_t + period:
                    next_t = time.perf_counter()   # 落后时跳过，不补发成串的帧
                wait_until(next_t)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        rx_thread.join(timeout=1.0)
        bus.close()
        if log_file:
            log_file.close()
        print(f"\n已停止。非关节帧 {counters['other']}，过短回包 {counters['short']}。"
              "MCU 会继续执行最后一帧命令（保持当前位置），给 VM 上电前请先给 MCU 断电重启。")
    return 0


def write_snapshot(states, lock, snapshot_id: int, path: Path, trigger: str) -> None:
    new_file = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["snapshot", "time", "trigger", "joint", "label", "reply_id",
                             "angle_raw", "angle_hex", "single_turn_deg", "delta_deg"])
        stamp = datetime.now().isoformat(timespec="seconds")
        with lock:
            for st in states:
                if st.fb is None:
                    continue
                j = st.joint
                writer.writerow([snapshot_id, stamp, trigger, j.name, j.label, f"0x{j.reply_id:03X}",
                                 st.fb.angle_raw, f"0x{st.fb.angle_raw:04X}",
                                 f"{j.counts_to_deg(st.fb.angle_raw):.3f}",
                                 f"{j.counts_to_deg(st.unwrap.position):.3f}"])


# ---------------------------------------------------------------- bench

def cmd_bench(args) -> int:
    rates = [float(x) for x in args.rates.split(",") if x.strip()]
    joints = proto.load_joints(args.joints)
    reply_ids = [j.reply_id for j in joints]
    confirm([
        f"bench 会依次以 {', '.join(f'{r:g}' for r in rates)} Hz 各发送 {args.seconds:g} s 全零 0x301。",
        "各 MCU 会保持在收到第一帧时的位置。建议断开电机电源 VM 运行，运行前给 MCU 断电重启。",
    ], args.yes)
    bus = open_bus(args)
    raise_process_priority()

    stop = threading.Event()
    chunks: list[tuple[float, bytes]] = []

    def rx_loop():
        buf = (hc.CanFDMsg * 512)()
        while not stop.is_set():
            n = bus.receive(buf, 512, 20)
            if n > 0:
                chunks.append((time.perf_counter(), ctypes.string_at(buf, n * hc.MSG_SIZE)))

    rx_thread = threading.Thread(target=rx_loop, daemon=True)
    rx_thread.start()
    msg = hc.make_fd_message(proto.COMMAND_ID, bytes(proto.COMMAND_LEN), echo=True)
    windows = []
    try:
        with windows_timer_resolution():
            time.sleep(0.3)
            for rate in rates:
                period = 1.0 / rate
                calls = []          # (调用开始, 调用结束, 返回值)
                skipped = 0
                t0 = time.perf_counter()
                next_t = t0
                while next_t - t0 < args.seconds:
                    wait_until(next_t)
                    ts = time.perf_counter()
                    ret = bus.transmit(ctypes.byref(msg), 1, args.tx_timeout_ms)
                    calls.append((ts, time.perf_counter(), ret))
                    next_t += period
                    now = time.perf_counter()
                    if now > next_t + period:
                        missed = int((now - next_t) / period)
                        skipped += missed
                        next_t += missed * period
                windows.append((rate, t0, time.perf_counter(), calls, skipped))
                print(f"  {rate:g} Hz 发送完成：调用 {len(calls)} 次，因落后跳过 {skipped} 个周期")
                time.sleep(0.4)
    finally:
        stop.set()
        rx_thread.join(timeout=1.0)
        status = bus.status_text()
        bus.close()

    frames = []   # (host_t, hw_us, id, frame_type, dlc, data)
    for host_t, raw in chunks:
        for item in MSG_STRUCT.iter_unpack(raw):
            frames.append((host_t, item[1], item[0], item[2], item[3], item[10]))
    hw_unwrapped = unwrap_hw([f[1] for f in frames])
    frames = [(f[0], hw, f[2], f[3], f[4], f[5]) for f, hw in zip(frames, hw_unwrapped)]

    if args.csv:
        LOG_DIR.mkdir(exist_ok=True)
        path = LOG_DIR / f"bench_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["host_s", "hw_us", "id", "frame_type", "dlc"])
            for fr in frames:
                w.writerow([f"{fr[0]:.6f}", fr[1], f"0x{fr[2]:03X}", f"0x{fr[3]:02X}", fr[4]])
        print(f"原始帧已保存：{path}")

    print(f"\n总线状态（结束时）：{status}")
    for rate, t0, t1, calls, skipped in windows:
        report_window(rate, t0, t1, calls, skipped, frames, reply_ids)
    return 0


def report_window(rate, t0, t1, calls, skipped, frames, reply_ids) -> None:
    tail = t1 + 0.35
    window = [f for f in frames if t0 <= f[0] <= tail]
    echoes = sorted(f[1] for f in window if f[2] == proto.COMMAND_ID and f[3] & hc.FRAME_TX)
    ok_calls = [c for c in calls if c[2] == 1]
    print(f"\n==== 目标 {rate:g} Hz（{t1 - t0:.2f} s）====")
    print(f"PC 发送调用：成功 {len(ok_calls)}/{len(calls)}，落后跳过 {skipped} 个周期；"
          f"调用耗时 {stats_text([(c[1] - c[0]) * 1e3 for c in calls])}")
    starts = [c[0] for c in calls]
    print(f"PC 发送间隔：{stats_text([(b - a) * 1e3 for a, b in zip(starts, starts[1:])])}")
    if len(echoes) < 2:
        print("没有收到足够的发送回传（echo），无法统计总线时序。检查接线/波特率/终端电阻。")
        return
    gaps = [(b - a) / 1e3 for a, b in zip(echoes, echoes[1:])]
    real_rate = (len(echoes) - 1) / ((echoes[-1] - echoes[0]) / 1e6)
    print(f"总线实际发送：{len(echoes)} 帧，{real_rate:.1f} Hz；周期 {stats_text(gaps)}")

    replies = {rid: sorted(f[1] for f in window if f[2] == rid and not f[3] & hc.FRAME_TX)
               for rid in reply_ids}
    reply_host = {}
    for f in window:
        if f[2] in replies and not f[3] & hc.FRAME_TX:
            reply_host[(f[2], f[1])] = f[0]
    cycle_last_host = [None] * len(echoes)
    for rid in reply_ids:
        times = replies[rid]
        latency, missing = [], 0
        for k, e in enumerate(echoes):
            end = echoes[k + 1] if k + 1 < len(echoes) else e + 2e6 / rate
            i = bisect.bisect_right(times, e)
            if i < len(times) and times[i] < end:
                latency.append((times[i] - e) / 1e3)
                host = reply_host[(rid, times[i])]
                cycle_last_host[k] = host if cycle_last_host[k] is None else max(cycle_last_host[k], host)
            else:
                missing += 1
        print(f"  0x{rid:03X} 回包 {len(times)} 帧，丢 {missing}；相对命令帧 {stats_text(latency)}")

    delays = [f[0] - f[1] / 1e6 for f in window]
    base = min(delays)
    print(f"分析盒→PC 交付延迟（相对最快的一帧）：{stats_text([(d - base) * 1e3 for d in delays])}")
    if len(ok_calls) == len(echoes):
        rtt = [(h - c[0]) * 1e3 for c, h in zip(ok_calls, cycle_last_host) if h is not None]
        print(f"PC 端往返（发送调用开始→收齐本周期回包）：{stats_text(rtt)}；"
              f"周期 {1e3 / rate:.3f} ms")
    else:
        print(f"发送成功 {len(ok_calls)} 次但回传 {len(echoes)} 帧，数量不一致，跳过往返统计。")


# ---------------------------------------------------------------- sniff

def cmd_sniff(args) -> int:
    bus = open_bus(args, silent=True)
    print("静默监听：分析盒不应答 ACK、不发送。按 Ctrl+C 结束。")
    buf = (hc.CanFDMsg * 512)()
    counts: dict[int, int] = {}
    worst_gap: dict[int, int] = {}
    last_ts: dict[int, int] = {}
    t_end = time.perf_counter() + args.seconds if args.seconds > 0 else math.inf
    next_print = time.perf_counter() + 1.0
    try:
        while time.perf_counter() < t_end:
            n = bus.receive(buf, 512, 50)
            for i in range(max(n, 0)):
                can_id, ts = buf[i].ID, buf[i].TimeStamp
                counts[can_id] = counts.get(can_id, 0) + 1
                if can_id in last_ts:
                    gap = (ts - last_ts[can_id]) % HW_WRAP
                    worst_gap[can_id] = max(worst_gap.get(can_id, 0), gap)
                last_ts[can_id] = ts
            if time.perf_counter() >= next_print:
                next_print += 1.0
                parts = [f"0x{can_id:03X}:{counts[can_id]}帧/最大间隔"
                         f"{worst_gap.get(can_id, 0) / 1e3:.2f}ms" for can_id in sorted(counts)]
                print(" | ".join(parts) or "（这一秒没有帧）", "|", bus.status_text())
                counts.clear()
                worst_gap.clear()
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()
    return 0


# ---------------------------------------------------------------- main

def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--channel", type=int, default=0)
    parser.add_argument("--nominal-baud", type=int, default=1_000_000)
    parser.add_argument("--data-baud", type=int, default=4_000_000)
    parser.add_argument("--no-termination", action="store_true", help="不接通分析盒内部 120Ω（仅电子开关型号有效）")
    parser.add_argument("--joints", type=Path, default=proto.DEFAULT_JOINTS_CSV)
    parser.add_argument("--yes", action="store_true", help="跳过发送前的确认")
    parser.add_argument("--fake", action="store_true", help="不接硬件，用假总线自测本工具")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("scan", help="列出分析盒通道")

    p = sub.add_parser("monitor", help="标定监视")
    p.add_argument("--rate", type=float, default=100.0)
    p.add_argument("--seconds", type=float, default=0.0, help="0 = 一直运行到按 q（或创建 logs/monitor.stop）")
    p.add_argument("--log", action="store_true", help="逐帧记录回包到 logs/")
    p.add_argument("--auto-snapshot", type=lambda s: int(s, 0), default=None, metavar="ID",
                   help="该关节（回包 ID，如 0x402）静止一段时间后自动记快照")
    p.add_argument("--hold", type=float, default=1.5, help="自动快照所需静止时间 s，默认 1.5")
    p.add_argument("--min-step-deg", type=float, default=5.0, help="两条自动快照之间至少相差的角度，默认 5°")
    p.add_argument("--headless", action="store_true", help="不画表格，每 3 s 打印一行状态（后台运行用）")

    p = sub.add_parser("bench", help="通信基准")
    p.add_argument("--rates", default="100,200,400,800,1000")
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--tx-timeout-ms", type=int, default=100)
    p.add_argument("--csv", action="store_true", help="保存原始帧到 logs/")

    p = sub.add_parser("sniff", help="静默监听")
    p.add_argument("--seconds", type=float, default=0.0, help="0 = 一直监听")
    return parser


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    args = make_parser().parse_args()
    handlers = {"scan": cmd_scan, "monitor": cmd_monitor, "bench": cmd_bench, "sniff": cmd_sniff}
    return handlers[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
