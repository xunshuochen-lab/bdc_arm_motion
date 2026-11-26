"""Linux SocketCAN（CAN FD）收发，接口和 hcanbus.HCanFD 一样：arm_test.py 加 --iface can0 就能直接在 Linux 主控上跑。

can0 的波特率、采样点、sjw 先用 ip link 配好（1M/4M，见 docs/firmware_interface.md）；这里只开原始套接字，不改接口配置。
- 收：只收标准帧 0x400～0x41F（两只手臂的回包），另外收错误帧；
  总线关闭、控制器进入被动错误后 status() 的 BusStatus 置 0x04 / 0x02（一直保持），arm_test.py 据此中止。
- 时间戳：读到帧时的 perf_counter（µs），和假手臂一样；只用来在 40 ms 窗口里算速度。
"""

from __future__ import annotations

import ctypes
import select
import socket
import struct
import time
from pathlib import Path

import hcanbus as hc

CANFD_MTU, CAN_MTU = 72, 16
CANFD_BRS = 0x01
CANFD_FRAME = struct.Struct("=IBBBB64s")         # can_id, len, flags, res0, res1, data
CAN_FRAME = struct.Struct("=IB3x8s")
CAN_FILTER = struct.Struct("=II")
CAN_RAW_ERR_FILTER = 2                           # linux/can/raw.h（Python 的 socket 模块没有这个常量）

CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG = 0x80000000, 0x40000000, 0x20000000
CAN_SFF_MASK = 0x7FF
# linux/can/error.h
CAN_ERR_TX_TIMEOUT, CAN_ERR_CRTL, CAN_ERR_PROT, CAN_ERR_ACK = 0x01, 0x04, 0x08, 0x20
CAN_ERR_BUSOFF, CAN_ERR_BUSERROR, CAN_ERR_RESTARTED = 0x40, 0x80, 0x100
CAN_ERR_CRTL_RX_PASSIVE, CAN_ERR_CRTL_TX_PASSIVE = 0x10, 0x20

RX_ID, RX_MASK = 0x400, 0x7E0                    # 0x400～0x41F


def _sysfs(iface: str, name: str) -> str | None:
    try:
        return (Path("/sys/class/net") / iface / name).read_text().strip()
    except OSError:
        return None


class SocketCanFD:
    """一个 SocketCAN 接口。发送和接收各用一个套接字，可以在不同线程里调用。"""

    def __init__(self, iface: str = "can0"):
        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("这个系统没有 SocketCAN（--iface 只能在 Linux 上用）")
        self.iface = iface
        if _sysfs(iface, "mtu") is None:
            raise RuntimeError(f"找不到 CAN 接口 {iface}")
        if _sysfs(iface, "mtu") != str(CANFD_MTU):
            raise RuntimeError(f"{iface} 没有开 CAN FD（MTU {_sysfs(iface, 'mtu')}）。先用 ip link 配置（见 docs/firmware_interface.md）")
        if not int(_sysfs(iface, "flags") or "0", 0) & 0x1:
            raise RuntimeError(f"{iface} 没有启用。先用 ip link 配置（见 docs/firmware_interface.md）")
        self.t0 = time.perf_counter()
        self.problem = None
        self.err_frames = 0
        self.bus_err_frames = 0
        self.tx = self._open(rx=False)
        try:
            self.rx = self._open(rx=True)
        except OSError:
            self.tx.close()
            raise

    def _open(self, rx: bool) -> socket.socket:
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            if rx:
                s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                             CAN_FILTER.pack(RX_ID, RX_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG))
                em = (CAN_ERR_TX_TIMEOUT | CAN_ERR_CRTL | CAN_ERR_BUSOFF | CAN_ERR_RESTARTED | CAN_ERR_PROT
                      | CAN_ERR_ACK | CAN_ERR_BUSERROR)
                try:
                    s.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, em)
                except OSError:
                    pass                                 # 驱动不支持也不影响收发
                s.setblocking(False)
            else:
                s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, b"")     # 发送套接字什么都不收
                s.settimeout(0.1)
            s.bind((self.iface,))
        except OSError:
            s.close()
            raise
        return s

    def timing_text(self) -> str:
        """波特率、采样点、sjw 是 can_up.sh 设的；这里只把 ip 命令看到的打印出来。"""
        import subprocess
        try:
            out = subprocess.run(["ip", "-details", "link", "show", self.iface], capture_output=True, text=True,
                                 timeout=2).stdout
        except (OSError, subprocess.SubprocessError):
            out = ""
        keep = [ln.strip() for ln in out.splitlines() if "bitrate" in ln or "can <" in ln or "state" in ln]
        return f"SocketCAN {self.iface}：" + ("；".join(keep) if keep else "（读不到 ip -details 的输出）")

    def transmit(self, msg_ptr, count: int = 1, timeout_ms: int = 100) -> int:
        m = msg_ptr._obj
        length = hc.DLC_TO_LEN[m.DLC & 0x0F]
        flags = CANFD_BRS if m.FrameType & hc.FRAME_BRS else 0
        frame = CANFD_FRAME.pack(m.ID & CAN_SFF_MASK, length, flags, 0, 0, bytes(m.Data[:64]))
        try:
            return 1 if self.tx.send(frame) == CANFD_MTU else 0
        except OSError:                          # 发送队列满（ENOBUFS）、总线关闭、超时
            return 0

    def _error_frame(self, can_id: int, data: bytes) -> None:
        self.err_frames += 1
        if can_id & CAN_ERR_BUSOFF:
            self.problem = "总线关闭（bus-off）"
        elif can_id & CAN_ERR_CRTL and data[1] & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE):
            self.problem = self.problem or "控制器进入被动错误（error passive）"
        elif can_id & CAN_ERR_TX_TIMEOUT:
            self.problem = self.problem or "发送超时"
        if can_id & (CAN_ERR_PROT | CAN_ERR_ACK | CAN_ERR_BUSERROR):
            self.bus_err_frames += 1

    def receive(self, buf, max_items: int, timeout_ms: int) -> int:
        try:
            ready, _, _ = select.select([self.rx], [], [], timeout_ms / 1000)
        except (OSError, ValueError):            # 已关闭
            return 0
        if not ready:
            return 0
        n = 0
        while n < max_items:
            try:
                raw = self.rx.recv(CANFD_MTU)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            if len(raw) == CANFD_MTU:
                can_id, length, _flags, _r0, _r1, data = CANFD_FRAME.unpack(raw)
                fd = True
            elif len(raw) == CAN_MTU:
                can_id, length, data = CAN_FRAME.unpack(raw)
                fd = False
            else:
                continue
            if can_id & CAN_ERR_FLAG:
                self._error_frame(can_id, data)
                continue
            if can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG):
                continue
            length = min(length, 64)
            m = buf[n]
            m.ID = can_id & CAN_SFF_MASK
            m.FrameType = (hc.FRAME_FD | hc.FRAME_BRS) if fd else 0
            m.DLC = hc.length_to_dlc(length)
            m.TimeStamp = int((time.perf_counter() - self.t0) * 1e6) & 0xFFFFFFFF
            ctypes.memmove(m.Data, data, length)
            n += 1
        return n

    def status(self):
        st = hc.CanStatus()
        st.BusStatus = 0x04 if self.problem and "bus-off" in self.problem else (0x02 if self.problem else 0x08)
        return st

    def status_text(self) -> str:
        return (f"{self.problem or '正常'}（错误帧 {self.err_frames}，其中总线错误 {self.bus_err_frames}；"
                f"累计计数看 ip -details -statistics link show {self.iface}）")

    def close(self) -> None:
        for s in (self.tx, self.rx):
            try:
                s.close()
            except OSError:
                pass
