"""禾华盛 USB CAN FD 分析盒 HCanbus.dll（x64）的 ctypes 封装。

只封装本项目用到的函数。接口语义见分析仪厂家的《动态库接口函数使用说明》（HCanbus.dll 是厂家的动态库，不随仓库发布，自己放到 win/ 下）：
- CANFD_Transmit 一次最多 100 帧，返回成功发送的帧数；
- CANFD_Receive 一次最多 2500 帧，有数据立即返回，不会等满；
- FrameType 加 0x40（echo）后，帧真正发上总线时会带硬件时间戳回到接收队列，
  用来测量总线上的实际发送时刻。
"""

from __future__ import annotations

import ctypes
from ctypes import c_int, c_ubyte, c_uint, c_ushort
from pathlib import Path

DEFAULT_DLL = Path(__file__).resolve().with_name("HCanbus.dll")

# FrameType 位定义（可组合）
FRAME_TX = 0x01        # 接收队列里出现时表示"这是本机发出帧的回传"
FRAME_FAIL = 0x02
FRAME_FD = 0x04
FRAME_BRS = 0x08
FRAME_ECHO = 0x40      # 发送时置位：发完后回传到接收队列

# CanFD_Config.Config 位定义
CFG_TERMINATION = 0x01      # 仅对电子开关控制终端电阻的型号有效
CFG_OFFLINE_WAKEUP = 0x02
CFG_AUTO_RETRANSMIT = 0x04

MODE_NORMAL = 0
MODE_SILENT = 2             # 静默：不应答 ACK、不发送，只监听
CANTYPE_ISO_FD = 1

DLC_TO_LEN = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)
MSG_SIZE = 80               # sizeof(CanFD_Msg)


def length_to_dlc(length: int) -> int:
    for dlc, size in enumerate(DLC_TO_LEN):
        if length <= size:
            return dlc
    raise ValueError(f"CAN FD 数据长度不能超过 64 字节：{length}")


class CanFDConfig(ctypes.Structure):
    _fields_ = [
        ("NomBaud", c_uint), ("DatBaud", c_uint),
        ("NomPre", c_ushort), ("NomTseg1", c_ubyte), ("NomTseg2", c_ubyte), ("NomSJW", c_ubyte),
        ("DatPre", c_ubyte), ("DatTseg1", c_ubyte), ("DatTseg2", c_ubyte), ("DatSJW", c_ubyte),
        ("Config", c_ubyte), ("Model", c_ubyte), ("Cantype", c_ubyte),
    ]


class CanFDMsg(ctypes.Structure):
    _fields_ = [
        ("ID", c_uint), ("TimeStamp", c_uint),
        ("FrameType", c_ubyte), ("DLC", c_ubyte), ("ExternFlag", c_ubyte), ("RemoteFlag", c_ubyte),
        ("BusStatus", c_ubyte), ("ErrStatus", c_ubyte), ("TECounter", c_ubyte), ("RECounter", c_ubyte),
        ("Data", c_ubyte * 64),
    ]


class CanStatus(ctypes.Structure):
    _fields_ = [
        ("BusStatus", c_ubyte), ("ErrStatus", c_ubyte),
        ("TECounter", c_ubyte), ("RECounter", c_ubyte), ("TimeStamp", c_uint),
    ]


class DevInfo(ctypes.Structure):
    _fields_ = [
        ("HW_Type", ctypes.c_char * 32), ("HW_Ser", ctypes.c_char * 32),
        ("HW_Ver", ctypes.c_char * 32), ("FW_Ver", ctypes.c_char * 32),
        ("MF_Date", ctypes.c_char * 32),
    ]


assert ctypes.sizeof(CanFDMsg) == MSG_SIZE
assert ctypes.sizeof(CanFDConfig) == 20

BUS_STATUS_TEXT = (
    (0x01, "错误警告"), (0x02, "错误被动"), (0x04, "Bus-off"), (0x08, "总线正常"),
    (0x10, "仲裁错误"), (0x20, "发送邮箱空"), (0x40, "接收溢出"), (0x80, "接收满"),
)
ERROR_TEXT = {0: "无", 1: "位填充", 2: "格式", 3: "ACK", 4: "隐性位", 5: "显性位", 6: "CRC"}


def load_dll(path: Path = DEFAULT_DLL) -> ctypes.WinDLL:
    if not path.exists():
        raise RuntimeError(f"找不到 {path}")
    dll = ctypes.WinDLL(str(path))
    p_msg = ctypes.POINTER(CanFDMsg)
    signatures = {
        "CAN_ScanDevice": ([], c_int),
        "CAN_OpenDevice": ([c_uint], c_int),
        "CAN_CloseDevice": ([c_uint], c_int),
        "CAN_GetDevType": ([c_uint], c_int),
        "CAN_ReadDevInfo": ([c_uint, ctypes.POINTER(DevInfo)], c_int),
        "CAN_SetFilter": ([c_uint, ctypes.c_byte, ctypes.c_byte, c_uint, c_uint, ctypes.c_byte], c_int),
        "CAN_GetStatus": ([c_uint, ctypes.POINTER(CanStatus)], c_int),
        "CANFD_Init": ([c_uint, ctypes.POINTER(CanFDConfig)], c_int),
        "CANFD_Transmit": ([c_uint, p_msg, c_uint, c_int], c_int),
        "CANFD_Receive": ([c_uint, p_msg, c_uint, c_int], c_int),
    }
    for name, (argtypes, restype) in signatures.items():
        func = getattr(dll, name)
        func.argtypes = argtypes
        func.restype = restype
    return dll


def scan(dll_path: Path = DEFAULT_DLL) -> list[dict]:
    """列出所有通道和设备信息；只打开再关闭通道，不初始化 CAN，不发帧。"""
    dll = load_dll(dll_path)
    count = dll.CAN_ScanDevice()
    result = []
    for channel in range(max(count, 0)):
        entry = {"channel": channel, "type": dll.CAN_GetDevType(channel)}
        if dll.CAN_OpenDevice(channel) == 0:
            info = DevInfo()
            if dll.CAN_ReadDevInfo(channel, ctypes.byref(info)) == 0:
                for field, _ in DevInfo._fields_:
                    entry[field] = getattr(info, field).decode("ascii", "replace")
            dll.CAN_CloseDevice(channel)
        else:
            entry["error"] = "打开失败（HCANView 或其他程序占用？）"
        result.append(entry)
    return result


class HCanFD:
    """一个 CAN FD 通道。发送/接收可以在不同线程里调用（ctypes 调用期间会释放 GIL）。"""

    def __init__(
        self,
        channel: int = 0,
        nominal_baud: int = 1_000_000,
        data_baud: int = 4_000_000,
        termination: bool = True,
        silent: bool = False,
        dll_path: Path = DEFAULT_DLL,
    ):
        self.dll = load_dll(dll_path)
        self.channel = channel
        self._opened = False
        count = self.dll.CAN_ScanDevice()
        if count <= 0:
            raise RuntimeError("没有扫描到 USB CAN 设备")
        if not 0 <= channel < count:
            raise RuntimeError(f"通道 {channel} 不存在，共扫描到 {count} 个通道")
        if self.dll.CAN_OpenDevice(channel) != 0:
            raise RuntimeError(f"打开通道 {channel} 失败：请先关闭 HCANView 等占用该通道的程序")
        self._opened = True

        flags = CFG_OFFLINE_WAKEUP | CFG_AUTO_RETRANSMIT
        if termination:
            flags |= CFG_TERMINATION
        # 位时序填 0，由 DLL 按波特率自动计算，采样点约 75%（与 MCU 的 75% 一致）
        cfg = CanFDConfig(nominal_baud, data_baud, 0, 0, 0, 0, 0, 0, 0, 0, flags,
                          MODE_SILENT if silent else MODE_NORMAL, CANTYPE_ISO_FD)
        if self.dll.CANFD_Init(channel, ctypes.byref(cfg)) != 0:
            self.close()
            raise RuntimeError(f"通道 {channel} CAN FD 初始化失败")
        self.actual = cfg   # DLL 回填的实际波特率和位时序
        # 过滤器 0：一个 32 位过滤器，ID/掩码全 0 = 接收全部
        if self.dll.CAN_SetFilter(channel, 0, 1, 0, 0, 1) != 0:
            self.close()
            raise RuntimeError(f"通道 {channel} 过滤器设置失败")

    def timing_text(self) -> str:
        c = self.actual
        nom_sp = (1 + c.NomTseg1) / (1 + c.NomTseg1 + c.NomTseg2) if c.NomTseg1 else float("nan")
        dat_sp = (1 + c.DatTseg1) / (1 + c.DatTseg1 + c.DatTseg2) if c.DatTseg1 else float("nan")
        return (f"仲裁 {c.NomBaud} bps (pre={c.NomPre} seg1={c.NomTseg1} seg2={c.NomTseg2} "
                f"sjw={c.NomSJW}, 采样点≈{nom_sp:.1%})；数据 {c.DatBaud} bps (pre={c.DatPre} "
                f"seg1={c.DatTseg1} seg2={c.DatTseg2} sjw={c.DatSJW}, 采样点≈{dat_sp:.1%})")

    def transmit(self, msgs, count: int, timeout_ms: int = 100) -> int:
        return self.dll.CANFD_Transmit(self.channel, msgs, count, timeout_ms)

    def receive(self, buf, max_items: int, timeout_ms: int) -> int:
        return self.dll.CANFD_Receive(self.channel, buf, max_items, timeout_ms)

    def status(self) -> CanStatus | None:
        st = CanStatus()
        if self.dll.CAN_GetStatus(self.channel, ctypes.byref(st)) != 0:
            return None
        return st

    def status_text(self) -> str:
        st = self.status()
        if st is None:
            return "总线状态读取失败"
        names = "|".join(text for mask, text in BUS_STATUS_TEXT if st.BusStatus & mask) or "未置位"
        err = ERROR_TEXT.get(st.ErrStatus, f"0x{st.ErrStatus:02X}")
        return f"{names} 错误={err} TEC={st.TECounter} REC={st.RECounter}"

    def close(self) -> None:
        if self._opened:
            self.dll.CAN_CloseDevice(self.channel)
            self._opened = False


def make_fd_message(can_id: int, payload: bytes, echo: bool = False) -> CanFDMsg:
    """构造一帧标准 ID 的 CAN FD + BRS 报文；长度不足 DLC 档位时补 0。"""
    dlc = length_to_dlc(len(payload))
    msg = CanFDMsg()
    msg.ID = can_id
    msg.FrameType = FRAME_FD | FRAME_BRS | (FRAME_ECHO if echo else 0)
    msg.DLC = dlc
    ctypes.memmove(msg.Data, payload, len(payload))
    return msg
