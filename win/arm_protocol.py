"""上肢 CAN FD 协议（与当前 arm 固件逐字节对应，固件不改）。

下发 0x301：必须正好 64 字节（MCU 只认 length==64），32 个小端 int16；
    关节占 slot..slot+2 = P_ref, V_ff, PWM_ff。
    P_ref  相对"本次上电后 MCU 收到第一帧 0x301 时的位置"的累计 count（int16）；
    V_ff   速度前馈，1 raw = 64 count/s；10000 是"清速度积分"哨兵值；
    PWM_ff 直接叠加到速度 PI 输出后的 PWM（±5999）。
回包 0x40N：收到一帧有效 0x301 回一帧，前 8 字节 = 4 个 int16：
    单圈编码器 0..32767、PLL 速度 raw、速度环误差、速度环积分；后 4 字节不用。
关节表 direction = -1 的关节（第三只手臂的肘：编码器减小 = 弯）：收发时整体取反（orient_feedback / orient_command），
    上位机里一律“关节正方向 = 编码器增大”；zero_raw 照总线上读到的原始值填，载入时换算。
"""

from __future__ import annotations

import csv
import struct
from dataclasses import dataclass, replace
from pathlib import Path

COMMAND_ID = 0x301
COMMAND_LEN = 64
COMMAND_VALUES = COMMAND_LEN // 2
FEEDBACK_MIN_LEN = 8
ENCODER_COUNTS = 32768
SPEED_RAW_COUNTS_PER_S = 64.0
INTEGRAL_RESET_VFF = 10000
FW_I_LIMIT_DEFAULT = 5800      # 固件 pid_T.h 默认积分限幅；joints.csv 的 fw_i_limit 留空时用它
INT16_MIN, INT16_MAX = -32768, 32767

DEFAULT_JOINTS_CSV = Path(__file__).resolve().parent.parent / "config" / "joints.csv"


@dataclass(frozen=True)
class Joint:
    name: str
    label: str
    reply_id: int
    slot: int
    gear: float
    zero_raw: int | None
    direction: int | None
    min_deg: float | None
    max_deg: float | None
    fw_pos_kp: int
    fw_pos_kd: int
    fw_spd_kp: int
    fw_spd_ki: int
    fw_i_limit: int | None = None
    can_id: int | None = None   # 回包实际的 CAN ID；两个关节共用一块板时 reply_id 只是记录、分析用的编号（第二只手臂大臂 0x404 → 0x403）
    fb_offset: int = 0          # 这个关节的 4 个 int16 在回包里的字节偏移（共用板的第二个电机 = 8）
    arm: str = ""               # 两只手臂一起跑（load_arms）时属于哪只（"2"/"3"），name 带前缀 "a2_"/"a3_"；单只手臂为空

    @property
    def prefix(self) -> str:
        return f"a{self.arm}_" if self.arm else ""

    @property
    def base_name(self) -> str:
        """不带手臂前缀的关节名（host_ff.json、重力耦合、整臂姿态都按它）。"""
        return self.name[len(self.prefix):]

    @property
    def rx_id(self) -> int:
        """收回包时认的 CAN ID。"""
        return self.can_id if self.can_id is not None else self.reply_id

    @property
    def i_limit(self) -> int:
        """速度环积分限幅（joints.csv 没填时按固件默认）。"""
        return self.fw_i_limit if self.fw_i_limit is not None else FW_I_LIMIT_DEFAULT

    @property
    def deg_per_count(self) -> float:
        return 360.0 / ENCODER_COUNTS / self.gear

    def counts_to_deg(self, counts: float) -> float:
        return counts * self.deg_per_count

    def speed_raw_to_dps(self, raw: float) -> float:
        return raw * SPEED_RAW_COUNTS_PER_S * self.deg_per_count

    @property
    def unique_half_range_deg(self) -> float:
        """单圈编码器只能在零点 ±180/gear° 内唯一判断关节位置（肩滚转 3:1 → ±60°）。"""
        return 180.0 / self.gear

    def raw_to_deg(self, raw: int) -> float | None:
        """编码器原始值 → 离机械零点的关节角度，按最短方向取（结果在 ±unique_half_range_deg 内）。
        没标零点时返回 None。"""
        if self.zero_raw is None:
            return None
        half = ENCODER_COUNTS // 2
        return ((raw - self.zero_raw + half) % ENCODER_COUNTS - half) * self.deg_per_count


def _optional(text: str, cast):
    text = text.strip()
    return cast(text) if text else None


def load_joints(path: Path = DEFAULT_JOINTS_CSV) -> list[Joint]:
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(line for line in f if not line.lstrip().startswith("#")))
    joints = []
    for row in rows:
        direction = _optional(row["direction"], int)
        if direction not in (None, 1, -1):
            raise ValueError(f"{path}: {row['name']} 的 direction 只能是 1、-1 或空")
        zero_raw = _optional(row["zero_raw"], lambda s: int(s, 0))
        if direction == -1 and zero_raw is not None:
            zero_raw = (-zero_raw) % ENCODER_COUNTS          # 换到取反后的坐标
        joints.append(Joint(
            name=row["name"].strip(),
            label=row["label"].strip(),
            reply_id=int(row["reply_id"], 0),
            slot=int(row["slot"]),
            gear=float(row["gear"]),
            zero_raw=zero_raw,
            direction=direction,
            min_deg=_optional(row["min_deg"], float),
            max_deg=_optional(row["max_deg"], float),
            fw_pos_kp=int(row["fw_pos_kp"]),
            fw_pos_kd=int(row["fw_pos_kd"]),
            fw_spd_kp=int(row["fw_spd_kp"]),
            fw_spd_ki=int(row["fw_spd_ki"]),
            fw_i_limit=_optional(row.get("fw_i_limit") or "", int),
            can_id=_optional(row.get("can_id") or "", lambda s: int(s, 0)),
            fb_offset=int((row.get("fb_offset") or "0").strip() or 0),
        ))
    slots = [j.slot for j in joints]
    ids = [j.reply_id for j in joints]
    if len(set(slots)) != len(slots) or len(set(ids)) != len(ids):
        raise ValueError(f"{path}: slot 或 reply_id 重复")
    rx = [(j.rx_id, j.fb_offset) for j in joints]
    if len(set(rx)) != len(rx):
        raise ValueError(f"{path}: 两个关节的回包 ID + 字节偏移重复")
    for j in joints:
        if not 0 <= j.slot <= COMMAND_VALUES - 3:
            raise ValueError(f"{j.name}: slot {j.slot} 越界")
    return joints


def load_arms(paths: dict) -> list[Joint]:
    """几只手臂一起跑：{手臂: joints.csv 路径} → 合并的关节表，关节名加前缀 "a2_"/"a3_"、显示名加 "2号"/"3号"。
    同一帧 0x301 里各占各的槽位，回包 ID 各不相同（第二只 0x401～0x405，第三只 0x406～0x410）。"""
    joints = []
    for arm, path in paths.items():
        for j in load_joints(Path(path)):
            joints.append(replace(j, name=f"a{arm}_{j.name}", label=f"{arm}号{j.label}", arm=str(arm)))
    slots = [s for j in joints for s in range(j.slot, j.slot + 3)]
    ids = [j.reply_id for j in joints]
    rx = [(j.rx_id, j.fb_offset) for j in joints]
    if len(set(slots)) != len(slots) or len(set(ids)) != len(ids) or len(set(rx)) != len(rx):
        raise ValueError(f"{', '.join(map(str, paths.values()))}：两只手臂的 0x301 槽位或回包 ID 重叠")
    return joints


def joints_for(meta: dict | None = None) -> list[Joint]:
    """一份运行记录用的是哪张关节表（meta["joints_csv"]，第二/三只手臂 = config/arm2、arm3/joints.csv；
    两只手臂一起跑时 meta["arms_csv"] = {手臂: 路径}）；旧记录没有就用默认表。"""
    arms = (meta or {}).get("arms_csv")
    if arms:
        return load_arms(arms)
    p = (meta or {}).get("joints_csv")
    return load_joints(Path(p)) if p and Path(p).exists() else load_joints()


def check_int16(value: int, what: str) -> int:
    value = int(value)
    if not INT16_MIN <= value <= INT16_MAX:
        raise ValueError(f"{what}={value} 超出 int16")
    return value


def clamp_int16(value: float) -> int:
    return max(INT16_MIN + 1, min(INT16_MAX, int(round(value))))


def encode_command(commands: dict[int, tuple[int, int, int]]) -> bytes:
    """commands: {slot: (P_ref, V_ff, PWM_ff)}；未给出的关节和保留字段全部为 0。"""
    values = [0] * COMMAND_VALUES
    for slot, (p_ref, v_ff, pwm_ff) in commands.items():
        values[slot] = check_int16(p_ref, "P_ref")
        values[slot + 1] = check_int16(v_ff, "V_ff")
        values[slot + 2] = check_int16(pwm_ff, "PWM_ff")
    return struct.pack("<32h", *values)


@dataclass(frozen=True)
class Feedback:
    angle_raw: int      # 单圈编码器 0..32767
    speed_raw: int      # PLL 速度，1 raw = 64 count/s
    pi_error: int       # 速度环误差（速度设定 - 实测速度）
    pi_integral: int    # 速度环积分（±5800 限幅）


def decode_feedback(data: bytes) -> Feedback:
    if len(data) < FEEDBACK_MIN_LEN:
        raise ValueError(f"回包只有 {len(data)} 字节")
    return Feedback(*struct.unpack_from("<4h", data, 0))


def orient_feedback(fb: Feedback, joint: Joint) -> Feedback:
    """direction = -1 的关节：回包换到关节坐标（编码器、速度、误差、积分都取反）。"""
    if joint.direction != -1:
        return fb
    return Feedback((-fb.angle_raw) % ENCODER_COUNTS, -fb.speed_raw, -fb.pi_error, -fb.pi_integral)


def orient_command(joint: Joint, p_ref: int, v_ff: int, pwm_ff: int) -> tuple[int, int, int]:
    """direction = -1 的关节：下发前取反（清积分哨兵 V_ff = 10000 不取反）。"""
    if joint.direction != -1:
        return p_ref, v_ff, pwm_ff
    return -p_ref, (v_ff if v_ff == INTEGRAL_RESET_VFF else -v_ff), -pwm_ff


class Unwrapper:
    """把 0..32767 单圈角度展开成从第一帧开始的累计 count（与 MCU 内部累计方式相同）。"""

    def __init__(self, first_raw: int):
        self.first_raw = first_raw
        self.last_raw = first_raw
        self.position = 0

    def update(self, raw: int) -> int:
        delta = (raw - self.last_raw + ENCODER_COUNTS // 2) % ENCODER_COUNTS - ENCODER_COUNTS // 2
        self.position += delta
        self.last_raw = raw
        return self.position
