"""单关节测试工具（分析盒 + 当前固件）。被测关节先自动回到机械零点，再按测试脚本动；其余关节保持不动。

测试类型：
  steps   阶跃：依次跳到各目标并保持 --hold 秒，看上升、超调、振荡、静差；--step-speed 给了就按这个速度平滑走过去再保持。
  sweep   匀速往返：在 ±--amp 之间按各速度来回（梯形速度，带 V_ff），用来辨识摩擦/重力/反电势。
  points  标定点：平滑移到各目标，停稳后等你量实际角度、输入数值回车，再去下一点。用来检查编码器线性度。
  home    只回零，停在零点。
  multi   多关节同时运动：--multi 给每个关节的 中心:幅度:速度，各关节一起往返 --cycles 次，最后一起回零；
          参与的关节都回零、都按 host_ff.json 加补偿、都按被测关节检查。记录 logs/run_multi_*.csv。
  show    编排：--script 给一个 JSON 编排（每步：at 时刻、joint、to 目标角、speed），各关节按时间各走各的、可以重叠，
          做挥手之类的自由动作；用到的关节都回零、都加补偿和安全检查。记录 logs/run_show_*.csv。
  hand    手转：回零后被测关节放松（P_ref 跟随实测、每帧清积分），用手慢慢转 --seconds 秒，其余关节保持；
          不能断 VM 时检查编码器用（python encoder_check.py <记录> --joint ...）。手放开的位置就是结束位置。

例（角度一律是关节角度，相对机械零点 = joints.csv 的 zero_raw；正方向 = 编码器增大的方向）：
  python arm_test.py steps  --joint shoulder_roll --targets "2,0,-2,0,5,0,-5,0" --hold 2
  python arm_test.py sweep  --joint shoulder_roll --amp 10 --speeds "5,10,20" --cycles 2
  python arm_test.py points --joint shoulder_roll --targets "0,10,20,10,0,-10,-20,-10,0" --max-deg 20
  python arm_test.py home   --joint shoulder_roll

回零（--home）：
  · 默认只让被测关节回零；--home all：所有标了零点的关节一起回零（肩俯仰除外，要回就写进列表）；
    零点在限位端的关节（肘 0~90°）回到限位内留 10° 的位置（肘 +10°）；
    --home elbow,upper_arm：被测关节加上列出的关节；--home none：不回零，角度相对上电时的姿态。
  · 编码器是单圈的。肩滚转 3:1，编码器一圈只对应关节 120°，工具默认按"离零点 60° 以内"判断位置，
    所以上电前让肩滚转大致在零点附近。回零前会打印判断出的角度，你核对后输入 yes 才会动。
    关节停在大角度断电后（比如中止在 +85°），用 --start-near shoulder_roll=85 告诉工具大概位置。
  · 回零是"牵着走"：参考最多领先实际位置 2°，关节跟不上（摩擦大）时参考原地等它。
  · 测试结束：被测关节回到 0 并停在零点。这时 P_ref 不为 0，下次运行前要断电重启
    （断电后关节还在零点附近，下次回零就很短）。加 --return-to-start 则回到上电位置，下次不必重新上电。

上位机补偿（PWM_ff，确认回零后 0.5 s 内渐增；参数默认取 config/host_ff.json 里该关节调好的值，
回零的关节都按它加补偿，被测关节可以用下面的选项覆盖；--ignore-ff-config 让被测关节从零开始）：
  --fric-ff 300          参考在动时 PWM_ff = ±300（按参考速度方向）；--fric-ramp 15 低速时渐变，起停不突跳
  --visc-ff 2.6          再加 2.6×参考速度（°/s）；"1,2" 正反向分开
  --spring-ff 4          再加 4×离机械零点的参考角（°），停住时也加（回中负载）
  --grav-ff 120          再加 120·sin(参考角 - --grav-zero-deg)，停住时也加（中止后也保留这一项，免得手臂掉下来）
  --grav-zero-deg -90    重力力矩为零（自然下垂）时的关节角；零点在水平位置的肩俯仰用 -90 → 816·cos(θ)
  --damp-ff 3            主动阻尼：再加 -3×(编码器实测速度 - 参考速度)；--damp-window 拟合窗口，--damp-max 限幅
  --stiction-ff "90,540" 起步补偿：参考在动、关节卡住落后时再加（正向,反向），动起来就撤
  --kp-ff 20             上位机位置项：再加 20×(参考-实际)（°），补固件位置环太弱
  --hold-assist 1.5      停住时离目标 >1.5° 且卡住，按误差方向加摩擦+起步力推到位
  --reset-i              每段移动开始清一次固件积分（--no-reset-i 关掉）
  V_ff 默认 = 参考速度；--no-vff 关掉。

规则（VM 和 MCU 一起上电，电机始终有电）：
  · 启动后先发全 0：所有关节保持在 MCU 本次上电后收到第一帧 0x301 时的位置。所以每次上电后，
    只用本工具发命令；用过 HCANView 发非 0 命令，就要先断电重启。
  · 中途中止（安全检查触发 / Ctrl+C）：先刹车（P_ref 跟着实测位置，最多 1.5 s）、等关节停住再保持在那里；下次运行前必须断电重启。
    还没开始动就取消（回零前没输入 yes / Ctrl+C）不算中止，不必重新上电。

两只手臂一起跑（--arm 24）：第二只（槽位 0~14、回包 0x401~0x405）和第四只（槽位 15~29、回包 0x406~0x410）在同一帧 0x301 里，
  关节表、补偿参数各用 config/arm2、config/arm4 的；关节名加前缀 a2_ / a4_（--multi、编排、--home、--pose 都要写全名，
  --track-max-joint、--set 写不带前缀的名字＝两只手臂都设）。重力耦合、整臂姿态只看同一只手臂的关节。
  记录在 logs/arm24/；会话状态同时写 logs/arm2、logs/arm4 的（任一只上次没正常结束都要先断电重启）。

在 Linux 主控上跑（--iface can0）：经 SocketCAN 直接连总线（先用 ip link 把 can0 配成 CAN FD 1M/4M），其余和 Windows 上一样。
  Linux 上 SIGTERM / SIGHUP（被 ROS 节点停掉、SSH 断开）和 Ctrl+C 一样：动过就刹车中止；刹车过程中不再被信号打断。
"""

from __future__ import annotations

import argparse
import collections
import csv
import ctypes
import json
import math
import os
import queue
import signal
import sys
import threading
import time
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from pathlib import Path

import arm_protocol as proto
import hcanbus as hc
from arm_tool import LOG_DIR, percentile, wait_until, windows_timer_resolution

STATE_NAME = "session_state.json"
DUAL_ARMS = {"23": ("2", "3"), "24": ("2", "4")}  # --arm 24：第二只 + 第四只一起跑（--arm 23 只剩假手臂）
# 2026-10-30 第三只烧坏，11-03 起 0x406～0x410、槽位 15～29 是第四只：再用第三只的零点、方向、补偿去驱动会乱动（只剩假手臂能跑）
RETIRED_ARMS = {"3": "第三只已烧坏，0x406～0x410 现在是第四只，用 --arm 4", "23": "第三只已烧坏（0x406～0x410 现在是第四只），两只一起跑用 --arm 24"}
STALL_FRACTION = 0.95          # |积分| ≥ 它 × 该关节积分限幅（joints.csv fw_i_limit）……
STALL_ERR_DEG = 1.0            # ……且偏离参考超过这么多，持续 --stall-sec，判为堵转
PUSH_STUCK_PWM = 3000          # 输出 PWM 超过它（满量程 5999，正常抬手最多约 2400）……
PUSH_STUCK_SEC = 1.0           # ……持续这么久……
PUSH_STUCK_MOVE_DEG = 1.0      # ……却走不到这么多度，判为推不动，不等积分顶满（11-04 第四只肩俯仰不动，PWM 涨到满量程 8.7 s 才中止）
REPLY_TIMEOUT = 0.15           # s：任一关节这么久没回包就中止
NO_AUTO_HOME = {"shoulder_pitch"}  # --home all 不含它：增益没调好、扛重力弱（积分不动区宽，见 joints.csv）
HOME_LEASH_DEG = 2.0           # 回零时参考最多领先实际位置这么多（至少这么多，见 home_leash_deg），再多就原地等关节跟上
RETURN_LEASH_DEG = 5.0         # 回上电位置时有上位机补偿的关节的领先量上限：卡住冲开时固件只追这么多（10-27 第二只手臂肩俯仰领先 14° 冲开、153°/s 中止）
HOME_STUCK_SEC = 6.0           # 回零时参考原地等超过这么久（关节推不动）就中止
LIMIT_MARGIN_DEG = 10.0        # 测试目标离 joints.csv 的限位至少这么远
LIMIT_GUARD_DEG = 3.0          # 运行中离限位不到这么远就中止
HELD_GUARD_SLACK_DEG = 3.0     # 上电就在保护带里、只保持不动的关节：允许再往限位走这么多（被重力压到限位上）
FW_DEADBAND = 100              # count：固件 |位置误差| 和 |速度| 都小于它时清零误差和积分
FRIC_FF_MAX = 1000             # --fric-ff 上限（PWM）
FF_RAMP_IN = 0.5               # s：开始回零时前馈（主要是重力项）从 0 渐增到全值，不让齿轮箱突然受力
FF_TOTAL_MAX = 1800            # 各项前馈加起来的 PWM_ff 限幅（肩俯仰重力约 840 + 摩擦 + 阻尼）
DAMP_MAX = 300                 # --damp-ff 阻尼项默认限幅（PWM），--damp-max 可改
ARRIVE_SEC = 0.5               # s：参考停下后摩擦项还按上一段方向、看落后量推到位的时间
ARRIVE_DONE = 0.2              # °：沿运动方向离参考不到它（或已越过）就算到位
ARRIVE_GAIN = 10.0             # (°/s)/°：摩擦渐变里落后量的权重（落后 ≥ fric_ramp/10 度时摩擦全给）
DAMP_AFTER_MOVE = 0.3          # s：参考停下后主动阻尼再保持这么久（被保持、没动过的关节不加阻尼）
DAMP_WINDOW = 0.010            # s：阻尼用的实测速度＝最近这么长时间编码器位置的拟合斜率（--damp-window 可改）
STICK_ON_DELAY = 0.040         # s：卡住持续这么久才加起步力
STICK_LOCKOUT = 0.150          # s：起步力撤掉后这么久内不再加（防止来回开关）
STICK_LAG = 0.3                # °：参考领先实际超过它（在运动方向上）才算"卡住落后"
STICK_STILL_PP = 0.8           # °：判“卡住”还要求窗口内位置峰峰小于它（真卡住只有噪声 0.3~0.5°；被甩得来回抖时峰峰几度）
BOOST_ASSIST_PWM = 30.0        # PWM：重力顺着运动方向拉超过它的路段才算（--assist-boost）
BOOST_MIN_DEG = 5.0            # °：这样的路段（不含最后 BOOST_END_DEG 到位段）至少这么长才提速
BOOST_END_DEG = 5.0
SOFT_STOP_STILL_DPS = 8.0      # °/s：软停止时关节速度低于它……
SOFT_STOP_STILL_SEC = 0.08     # ……持续这么久算停下，参考就定在那里
SOFT_STOP_MAX_SEC = 1.0        # s：参考到终点后最多跟这么久
POSE_MIN_SPEED = {"shoulder_pitch": 60.0, "elbow": 60.0, "shoulder_roll": 60.0}   # --pose 移动时的最低速度（低于它会一级一级卡）
POSE_ACCEL = 250.0
SEATED_PITCH = 35.0            # --seated：肘、大臂、小臂折着移动前后，肩俯仰先到至少这么高（手臂往外，前臂在大腿外侧）
SEATED_ROLL = 30.0             # --seated：肩俯仰只在肩滚转 ±这么多以内动（第四只 11-06 肩滚转过 48° 时肩俯仰推不动）
BOOST_MIN_SPEED = 40.0         # °/s：计划速度低于它的移动（回零、归位、移到姿态）不提速
BOOST_CRUISE_FRAC = 0.4        # 提速后匀速段至少占行程这么多（据此算需要的加速度）
MOVE_HOOK = None               # run() 里设：Move.start 时调用 MOVE_HOOK(move, refs)，可改 speed/accel（自动提速用）
ASSIST_LO, ASSIST_HI = 10.0, 40.0   # PWM：重力顺着运动方向拉超过 LO 开始减刹车，到 HI 减满（--assist-brake）
DITHER_MAX = 400               # --dither 上限（PWM）
DITHER_EDGE = 2.0              # °：抖动区两端各往外这么宽线性减到 0
SPOT_EDGE = 1.0                # °：卡点多推（spots）的范围两端各往外这么宽线性减到 0
SPOT_MAX = 800                 # spots 每个卡点多推的上限（PWM）
OVERSPEED_BRAKE_MAX = 600      # 超速刹车（overspeed_brake）限幅 PWM
KP_FF_MAX = 600                # --kp-ff 位置项限幅（PWM）
I_CARRY_MIN = 50               # i_carry：清积分时积分绝对值小于它就不转（PWM）
I_CARRY_LOCK = 0.02            # i_carry：转一次后这么久不再转（回包要过一两帧才反映清零，免得同一份积分转两次）
TRAJ_RESCUE_VMIN = 5.0         # °/s：连续轨迹卡住救援的 traj_* 参数只在参考速度 ≥ 它、且关节落后在运动方向上时用（参考几乎不动时
                               # 关节被别的关节甩动，按 traj_* 推会在齿轮间隙里来回弹：第四只肘 2026-11-06 15:28 肩滚转起步时 5.8～22°）
TRAJ_RESCUE_LAG = 3.0          # °：连续轨迹里落后在运动方向上超过它、实际速度不到参考一半，也算卡住（不要求原地不动）
TRAJ_REL_MOVE = 0.6            # °：traj_release 的撤力条件——起步力加上后沿原方向走出这么多（肘编码器静止噪声峰峰约 0.45°）……
TRAJ_REL_CONV = 0.3            # °：……并且落后比加力期间的最大值小了这么多（开始收敛）就撤
TRAJ_PROG_TAU = 0.020          # s：“进度”判据的预期位置 = 参考过一阶惯性的时间常数（traj_observe 只记录时用它）
TRAJ_I_CARRY = 0.15           # s：连续轨迹里卡住时攒的积分，冲开后清掉时转进前馈、这么久减到 0（关节自己的 i_carry 为 0 时）
ABORT_STILL_DPS = 10.0         # 中止后先刹车：所有关节 40 ms 拟合速度都低于它……
ABORT_STILL_SEC = 0.2          # ……持续这么久才把 P_ref 定住
ABORT_BRAKE_SEC = 1.5          # 刹车最多这么久（停不下来也定住）
INTERRUPT_REASON = ["Ctrl+C"]  # Linux 上被 SIGTERM / SIGHUP 打断时换成对应说明（interrupt_on_signals）
OSC_MIN_DPS = 100.0            # 振荡检测：固件速度超过它时的方向换向才算……
OSC_WINDOW = 1.0               # ……这么长时间内换向 --osc-max 次就中止
FAKE_START_OFFSETS = (-2500, -1000, 500, 2000, 3500)   # count：假手臂上电时各关节离零点多远


def home_leash_deg(joint: proto.Joint) -> float:
    """回零牵引的领先量：要大过固件"积分不动区"对应的位置误差（速度误差 < 2^20/ki 时正向不积分，
    换成位置误差 = 它 × 32768/KP），否则关节推不动时参考在原地等、积分又不涨，会一直卡住。
    肩滚转 ≈0.7° → 2°；肩俯仰 ≈7.6° → 9.8°。"""
    dz_counts = (1 << 20) / joint.fw_spd_ki * 32768 / joint.fw_pos_kp
    return max(HOME_LEASH_DEG, 1.3 * dz_counts * joint.deg_per_count)


FF_CONFIG = Path(__file__).resolve().parent.parent / "config" / "host_ff.json"


@dataclass
class FFParams:
    """一个关节的上位机补偿参数（PWM_ff 各项，见 config/host_ff.json 和 docs/compensation.md）。"""
    fric: tuple = (0.0, 0.0)          # 库仑摩擦（正向, 反向）：参考在动时按方向加
    fric_ramp: float = 0.0            # 参考速度低于它（°/s）时摩擦项按比例减小，起停不突跳
    cruise_fade_min: float = 0.0      # >0：参考速度 ≥ fric_ramp（匀速段）时关节冲到参考前面，摩擦项最多减到这个比例（0＝照旧能减到 0）。
                                      # 第二只手臂肩俯仰 2026-10-27：40°/s 往上超前 3～5° 时摩擦整个撤掉 → 停住 → 静摩擦攒够再冲，
                                      # 6～7 Hz 一停一冲，−70° 处冲到 158°/s 中止；留 0.7
    cruise_fade_vmin: float = 0.0     # cruise_fade_min 只在参考速度 ≥ max(fric_ramp, 它) 时起作用：慢速回零 / 回上电位置冲到前面时摩擦照旧撤到 0
                                      # （第三只的肘 2026-10-29：10°/s 回上电位置时已超前 2.3° 仍按 70% 往下推，冲开到 −5.0° 中止）
    visc: tuple = (0.0, 0.0)          # 速度项（正向, 反向），PWM / (°/s)
    grav: float = 0.0                 # 重力项：grav·sin(θ − grav_zero)
    grav_zero: float = 0.0            # 重力力矩为零（自然下垂）时的关节角
    grav_cos_joint: str = ""          # 重力项再乘 cos(该关节实测角 − grav_cos_zero)：例如肩俯仰的重力随肩滚转（整臂绕自身长轴转，俯仰轴倾斜）
    grav_cos_zero: float = 0.0
    grav_cos_frac: float = 1.0        # 重力里随 cos 变的比例：重力项 × ((1−frac) + frac·cos(...))；肩俯仰实测 0.71
    spring: float = 0.0               # 回中负载，PWM / °
    damp: float = 0.0                 # 主动阻尼 PWM / (°/s)，用编码器拟合速度
    damp_window: float = DAMP_WINDOW
    damp_max: float = DAMP_MAX
    stiction: tuple = (0.0, 0.0)      # 起步补偿（正向, 反向）：卡住落后时额外推一把
    stick_window: float = 0.030
    stick_vel: float = 5.0
    stick_ramp: float = 0.0           # 起步力从 0 渐增到满值的时间 s（0＝一下加满）；渐增时刚好冲开就撤，冲出去的余力小
    stick_min_vref: float = 0.0       # >0：参考速度低于它（°/s，减速到终点的最后一段）时不加起步力——卡住后硬推冲开会让弹性传动弹一下
    stall_accept: float = 0.0         # >0：参考停下后关节已停住、离目标不到它（°）就当到位，不再推（肘：卡在差 1～2.4° 处，硬推 1400 冲开会弹过 1°）
    soft_stop: float = 0.0            # >0：终点软停止——参考到终点后关节冲过目标时，参考跟着关节走到它自然停下就停在那里，
                                      # 不再拉回目标（最多接受冲过这么多度，超出的部分照常拉回）。求丝滑，终点精度放宽到它以内
    end_bias: tuple = (0.0, 0.0)      # 移动目标沿运动方向多给的角度（往正, 往负）°：常在离目标这么远处停住时用（肘往上 1.5）
    kp: float = 0.0                   # 上位机位置项 PWM / °
    traj_stiction: tuple = (0.0, 0.0)  # 连续轨迹里参考在走、关节卡住落后时的起步力（正向, 反向）；0＝用 stiction。停住时（参考速度 0）仍用 stiction，
                                      # 免得在负载小、齿轮间隙里来回弹（第二只肘 2026-11-06：stiction 800/250 时停在 10° 来回弹 7.5～15°）
    traj_stick_ramp: float = 0.0      # 上面那个起步力渐增到满的时间 s；0＝用 stick_ramp
    traj_kp: float = 0.0              # 连续轨迹里参考在走时的位置项 PWM / °；0＝用 kp
    traj_observe: bool = False        # 连续轨迹：把卡住救援的状态变化（现用判据、候选“进度”判据的触发和撤掉、原因）记进记录的 events，
                                      # 并按 TRAJ_PROG_TAU 算候选判据。只记录，不改变发力
    traj_release: bool = False        # 连续轨迹、参考在走时起步力的撤力条件：沿原方向走出 TRAJ_REL_MOVE° 且落后开始收敛就撤；
                                      # 参考换向、或已经越过当拍目标也撤。False＝只按原来的（判据不再满足才撤）
    traj_progress: float = 0.0        # > 0（时间常数 s）：连续轨迹里用“进度”判据提前判卡——参考过一阶惯性当预期位置，往回看一个窗
                                      # （参考走 1.5° 的时间，0.06～0.30 s），预期走了 ≥ 1°、实际不到它的三成、实际比预期落后 > 0.5°。0＝不用
    traj_progress_confirm: float = 0.020   # “进度”判据连续满足这么久才算（s）
    traj_progress_span: tuple = (0.0, 0.0)  # “进度”判据只在连续轨迹的这段时间里（起, 止，s，从轨迹开始算）参与判卡，段外只记录；0/0＝整条轨迹
    traj_lock_move: float = 0.0       # > 0（°）：连续轨迹、参考在走时，起步力因“判据不再满足”撤掉而关节从加力起沿加力方向走出不到这么多
                                      # （没把关节带动），就不进 STICK_LOCKOUT 锁定，判据从下一帧重新算（“进度”判据自己的锁定一起免掉）。
                                      # 0＝撤掉后总是锁定
    traj_lockout: float = 0.0         # > 0（s）：连续轨迹、参考还在往加力方向走时，起步力撤掉后的锁定时间用它代替 STICK_LOCKOUT
                                      # （“进度”判据自己的锁定也用它）。0＝用 STICK_LOCKOUT
    hold_assist: float = 0.0          # 停住补偿门限 °（0＝关）
    reset_i: bool = False             # 每段移动开始清一次固件积分
    i_cancel: float = 0.0             # >0：固件积分和运动方向相反时（>>20 取整造成的单向漂移）用 PWM_ff 抵消，最多这么多
    assist_boost: float = 0.0         # >0：一步移动的路径上重力顺着运动方向拉（> BOOST_ASSIST_PWM）超过 BOOST_MIN_DEG 度时，
                                      # 这一步提速到它 °/s（肩滚转 2026-10-20：负载下 85～110°/s 粘滑，≥140°/s 和阶跃都不卡）
    assist_boost_accel: float = 2000.0  # 提速时加速度峰值最多加到它（行程短时要更大加速度才到得了提速后的速度）
    i_free: bool = False              # 参考在动时每帧发清积分哨兵（V_ff=10000），这一帧丢掉的 V_ff 由 PWM_ff 补上
    i_carry: float = 0.0              # > 0：清积分（每段开始 reset_i / 每帧 i_free）时，清掉的固件积分顺着运动方向就转进 PWM_ff，
                                      # 这么多秒内线性减到 0（逆着的照旧清掉）。第二只手臂肘 2026-11-02 肩部抬起：停住时冲过了头、积分 −800 往下拉，
                                      # 往下起步一清，推力反而变小，卡 0.2 s 落后 13°
                                      # （+V_ff·kp>>20，固件输出和平常一样只是积分≈0）：固件积分不再抵消前馈、也不再单向漂
    assist_brake: float = 1.0         # 重力顺着运动方向拉时，阻尼“刹车”那一半乘它（1＝不变，0＝不刹）；推的那一半不变。
                                      # 肩滚转 2026-10-19：重力帮着走的区域冲出后被阻尼+固件一起刹停、再被静摩擦咬住 → 粘滑
    damp_lo: float = 0.0              # > 0：实测角（离机械零点）小于 damp_ramp[0] 时阻尼用它，大于 damp_ramp[1] 用 damp，中间线性过渡；0＝全程用 damp。
                                      # 第四只的肘 2026-11-19：阻尼 4 / 20 ms 在肘 11～32°（接近伸直，齿轮间隙没被重力压住）被轨迹开头那一窜
                                      # 激成约 10 Hz 振荡（三次中止）；弯到 86～106° 时同样的阻尼没有问题
    damp_ramp: tuple = (35.0, 50.0)   # damp_lo 的过渡角度（下, 上）°
    damp_load: tuple = (0.0, 0.0)     # damp_lo 的重力负载门限（下, 上）PWM：|静态 PWM（重力 + 回中）| 小于下值用 damp_lo，大于上值用 damp，
                                      # 中间线性；和角度条件取小的那个。(0, 0)＝不看负载。第二只的肘 2026-11-19：阻尼 4 / 20 ms 时“来回弹”
                                      # 在负载 300～400 每分钟 14 次、400～500 2.5 次、500～600 0.4 次、600 以上基本没有（负载小时齿轮间隙没被重力压住）
    assist_damp: float = 1.0          # 重力顺着运动方向拉时，整个阻尼项（推和刹两半）乘它（1＝不变，0＝这时不加阻尼）；参考刚停下的
                                      # DAMP_AFTER_MOVE 内按上一段的方向算。第二只的肘 2026-11-19：阻尼 4 配 assist_brake 0（往下只推不刹）
                                      # 时往下偶尔冲到 245～298°/s、冲过参考 10°；两半都留（assist_brake 1）时往下放到头 9～10 Hz 振荡
    dither: float = 0.0              # 区内抖动幅值 PWM：参考在动、实测角在 dither_zone 内时 PWM_ff 每帧换号 ±它（200 帧/s → 100 Hz 方波）
    dither_zone: tuple = ()           # (下, 上) 离机械零点的角度 °；空＝全程。肩滚转 +3..+35° 静摩擦≈1100、动摩擦≈400，粘滑（2026-10-19）
    dither_min_vref: float = 0.0      # 参考速度低于它（°/s）时不抖：慢速回零 / 回上电位置时抖动会让肘卡住后猛冲（第三只 2026-10-29 两次 179、406°/s）
    overspeed_brake: float = 0.0      # 超速刹车 PWM/(°/s)：实测速度（damp_window 拟合）沿运动方向比参考快出 overspeed_band 以上时，每多 1°/s 减这么多
                                      # （限 ±OVERSPEED_BRAKE_MAX）。只刹不推：卡住落后时不像阻尼那样再加推力。第三只的肘 2026-10-29：
                                      # 卡住冲开后以参考 1.5～2 倍速度追（冲开时多出的 ~500 PWM 只有固件速度环 3.4 + 阻尼 2 PWM/(°/s) 在刹），多关节 / 编排 158～207°/s 中止
    overspeed_band: float = 30.0      # °/s：超出参考这么多以内不刹（13 Hz 纹波 ±13～18°/s 不触发）
    fric_map: tuple = ((), ())        # 位置相关的附加摩擦（正向表, 反向表），表 = ((角度, 附加PWM), ...)，按实测角度插值
    spots: tuple = ()                 # 固定角度的卡点多推：((中心°, 半宽°, 往正多推 PWM, 往负多推 PWM), …)。实测角（离机械零点）在 中心±半宽 内
                                      # 沿运动方向多推这么多，两端各再往外 SPOT_EDGE 线性减到 0；和摩擦项一样乘渐变系数，不随姿态缩放。
                                      # 第二只的肘 2026-11-19：78～80.5° 两个方向 75～82% 的经过都停住（和速度、姿势、起步点无关），
                                      # 走着经过 79～80° 时往上要多约 180
    map_cos: bool = False            # 位置摩擦表也乘重力耦合系数的绝对值（grav_cos_joint）：随负载变的那部分摩擦跟着另一个关节变小
                                      # （第二只手臂肩部：俯仰的重力 ∝ cos(俯仰)·cos(滚转)，滚转的重力 ∝ sin(滚转)·sin(俯仰)，两边摩擦都随负载变）
    grav_kin: str = ""                # "elbow"：肘的重力按整条手臂的姿态算（kin_factor），代替 sin(θ − grav_zero)·耦合系数；
                                      # 肩部垂下、大臂 0° 时 = sin(肘)，大臂侧平举时 ≈ 0，手臂朝前水平时 = cos(肘)
    kin_fric: tuple = (0.0, 0.0)      # grav_kin 时随负载变的摩擦（抬, 放）× |kin_factor|：往重力反方向走用“抬”，顺着走用“放”（齿轮箱效率）
    kin_pitch_hang: float = 90.0      # 肩俯仰自然垂下时的角度（第二只手臂 +90，第一只 −90）
    kin_pitch_sign: float = 1.0       # 肩俯仰外展角 = kin_pitch_sign × (kin_pitch_hang − 肩俯仰角)（第二只手臂 +1，第一只 −1）
    kin_ua_sign: float = 1.0          # 大臂角的正方向和模型（绕大臂轴、从肩往肘看逆时针）是否相同（第二只手臂 +1，2026-10-27 实测）
    kin_hang_scale: bool = False      # grav_kin 时随负载的摩擦（kin_fric）和位置表再乘 |cos外展·cos滚转|：肩部离开垂下就变小
                                      # （第二只手臂 2026-10-27：肩俯仰 +45°、肩滚转 +45° 时往上只要垂下模型的约一半附加摩擦）
    kin_map_scale: bool = True        # kin_hang_scale 时位置表也乘那个系数；False＝位置表不随姿态缩放（第三只的肘：紧点在轻负载姿态反而要补得更多）
    kin_lift_const: bool = False      # grav_kin 时常数摩擦按“抬/放”选：往重力反方向走用 fric[0]、顺着走用 fric[1]（|系数| < 0.1 时线性过渡）；
                                      # 肩部垂下时抬 = 往正，和按方向选一样（第二只手臂肘 2026-10-27：大臂 +30°、滚转 +45° 时
                                      # 10～20° 重力帮着弯，往上用 720 冲出去、超前 3～4° 后停在 20° 等参考）
    kin_const_base: float = 0.0       # > 0 且 kin_hang_scale 时常数摩擦也随肩俯仰变：base + (原值 − base)×|cos外展|（垂下时不变）。
                                      # 第二只手臂肘 2026-11-02 不加前馈走台阶：肩俯仰 110° 时往上 / 往下都只要约 290，69° 时往上约 550～750，
                                      # 垂下时的 720 / 480 让肩部抬起后起步一下推出 +900，肘 50 ms 冲到 190～207°/s
    kin_lash: float = 0.0            # grav_kin 时重力系数过零附近（|F| < kin_lash_band）沿运动方向多给的推力，线性减到边上为 0：
                                      # 负载换向时传动齿隙要先走过去（第二只手臂肘 2026-10-27：大臂 +30°、滚转 +45° 时 F 在约 20° 过零，
                                      # 往上每趟都在 19.5～20.8° 卡住，推力要涨到约 1000～1100 才过去，动起来只要约 500）
    kin_lash_band: float = 0.04
    kin_beta: float = 0.0             # grav_kin "pitch"：手臂重力矩里“前臂绕肘”那部分的比例（肘伸直时整条手臂 = grav·cos俯仰·cos滚转，
                                      # 肘弯了前臂重心挪开，这部分按前臂方向算）；第二只手臂肘往外弯，垂下时肘弯起来会把肩俯仰往里拉
    kin_elbow_offset: float = 0.0     # grav_kin 时肘角（自己或 others 里的）先加上它再算（第二只 2026-10-29 换零位：新零点比原来弯 4.56°，
                                      # 加回去和原来调好的模型完全一样）
    kin_roll_offset: float = 0.0      # grav_kin 时肩滚转角先加上它再算（第三只 2026-10-29 换零位：新零点在原来的 −14.02°，取 −14.02 和原来调好的模型一样）
    kin_ua_offset: float = 0.0      # 大臂 0° 时肘的弯曲面相对“往前弯”转过的角度：0 = 往前弯（第一只手臂），
                                      # 90 = 在左右面里弯（第二只手臂 2026-10-27 实测：肩俯仰 +45° 时肘变重、肩滚转 +45° 时肘变轻）
    ff_max: float = FF_TOTAL_MAX      # 这个关节各项前馈加起来的限幅（第二只手臂的肘抬手腕往上要约 2000，放到 2600）

    def fric_extra(self, th_abs: float, sdir: int, others: dict | None = None) -> float:
        """实测角度 th_abs 处、往 sdir 方向走时的附加摩擦（表外取两端值）；map_cos 时再乘 |耦合系数|。"""
        if sdir == 0:
            return 0.0
        tbl = self.fric_map[0] if sdir > 0 else self.fric_map[1]
        kin, w = 0.0, 1.0
        if self.grav_kin in ("elbow", "upper_arm"):
            f = self.kin_factor(th_abs, others) if self.grav_kin == "elbow" else self.ua_factor(th_abs, others)
            w = self.kin_hang_w(others) if self.kin_hang_scale else 1.0
            kin = (self.kin_fric[0] if sdir * f > 0 else self.kin_fric[1]) * abs(f) * w
            if self.kin_lash and self.kin_lash_band > 0:
                kin += self.kin_lash * max(0.0, 1.0 - abs(f) / self.kin_lash_band)
        if not tbl:
            return kin
        k = (abs(self.cos_factor(others)) if self.map_cos else 1.0) * (w if self.kin_map_scale else 1.0)
        if th_abs <= tbl[0][0]:
            return kin + k * tbl[0][1]
        for (a0, v0), (a1, v1) in zip(tbl, tbl[1:]):
            if th_abs <= a1:
                return kin + k * (v0 + (v1 - v0) * (th_abs - a0) / (a1 - a0))
        return kin + k * tbl[-1][1]

    def spot_extra(self, th_abs: float, sdir: int) -> float:
        """实测角度 th_abs 处、往 sdir 方向走时卡点多推的量（正数；几个卡点重叠时取最大的）。"""
        if sdir == 0 or not self.spots:
            return 0.0
        best = 0.0
        for c, hw, up, dn in self.spots:
            w = max(0.0, min(1.0, (hw + SPOT_EDGE - abs(th_abs - c)) / SPOT_EDGE))
            best = max(best, w * (up if sdir > 0 else dn))
        return best

    def const_fric(self, sdir: int, th_abs: float | None, others: dict | None = None) -> float:
        """往 sdir 方向走的常数摩擦（正数）：一般按方向取 fric[0]/fric[1]；kin_lift_const 时按抬/放取。"""
        if sdir == 0:
            return 0.0
        if self.grav_kin == "elbow" and self.kin_lift_const and th_abs is not None:
            w = max(0.0, min(1.0, 0.5 + sdir * self.kin_factor(th_abs, others) / 0.2))   # 1 = 抬
            c = w * self.fric[0] + (1.0 - w) * self.fric[1]
            if self.kin_const_base > 0 and self.kin_hang_scale:      # 只看肩俯仰（肩滚转 +39° 的挥手姿势按 cos外展·cos滚转 降了 150，肘推不过 75～85°）
                c = self.kin_const_base + (c - self.kin_const_base) * abs(math.cos(self.kin_shoulder(others)[1]))
            return c
        return self.fric[0] if sdir > 0 else self.fric[1]

    def kin_shoulder(self, others: dict | None = None) -> tuple:
        """(滚转, 外展) 弧度；读不到的关节按垂下算。"""
        o = others or {}
        r = math.radians((o.get("shoulder_roll") or 0.0) + self.kin_roll_offset)
        pv = o.get("shoulder_pitch")
        return r, (math.radians(self.kin_pitch_sign * (self.kin_pitch_hang - pv)) if pv is not None else 0.0)

    def kin_hang_w(self, others: dict | None = None) -> float:
        """|cos外展·cos滚转|：肩部垂下时 1。"""
        r, ph = self.kin_shoulder(others)
        return abs(math.cos(ph) * math.cos(r))

    def pitch_factor(self, th_abs: float, others: dict | None = None) -> float:
        """grav_kin="pitch"：肩俯仰的重力系数（th_abs = 肩俯仰角）。重力矩 ∝ −cos滚转 × [sinφ + β·(f_y − sinφ)]：
        sinφ 是大臂方向的横向分量（φ = 外展角），f_y 是前臂方向的横向分量（肘角、大臂角按 kin_ua_offset/kin_ua_sign 换算）。
        肘伸直时 f_y = sinφ，就是原来的 −cos俯仰·cos滚转。"""
        o = others or {}
        r = math.radians((o.get("shoulder_roll") or 0.0) + self.kin_roll_offset)
        ph = math.radians(self.kin_pitch_sign * (self.kin_pitch_hang - th_abs))
        e = math.radians((o.get("elbow") or 0.0) + self.kin_elbow_offset)
        al = math.radians(self.kin_ua_sign * (o.get("upper_arm") or 0.0) + self.kin_ua_offset)
        fy = math.sin(al) * math.sin(e) * math.cos(ph) + math.cos(e) * math.sin(ph)
        return -math.cos(r) * (math.sin(ph) + self.kin_beta * (fy - math.sin(ph)))

    def ua_factor(self, th_abs: float, others: dict | None = None) -> float:
        """grav_kin="upper_arm"：大臂（绕大臂自身轴）受前臂重力的系数（th_abs = 大臂角）。前臂绕大臂轴的重力矩
        ∝ sin肘·(sinα·sin滚转 − cosα·cos滚转·sin外展)，α = kin_ua_sign·大臂角 + kin_ua_offset；返回要给的前馈方向（= −负载）。
        肩部垂下或肘伸直时为 0；侧平举、肘弯 90°、大臂 0° 时前臂竖直朝上，是不稳的平衡点（偏一点就往外倒）。"""
        o = others or {}
        r = math.radians((o.get("shoulder_roll") or 0.0) + self.kin_roll_offset)
        pv = o.get("shoulder_pitch")
        ph = math.radians(self.kin_pitch_sign * (self.kin_pitch_hang - pv)) if pv is not None else 0.0
        e = math.radians((o.get("elbow") or 0.0) + self.kin_elbow_offset)
        al = math.radians(self.kin_ua_sign * th_abs + self.kin_ua_offset)
        load = math.sin(e) * (math.sin(al) * math.sin(r) - math.cos(al) * math.cos(r) * math.sin(ph))
        return -self.kin_ua_sign * load

    def kin_factor(self, th_abs: float, others: dict | None = None) -> float:
        """grav_kin="elbow"：肘的重力系数。链：肩滚转（绕横轴，往前为正）→ 肩俯仰（外展）→ 大臂（绕大臂轴）→ 肘（往前弯为正）。
        前臂重心方向 f、肘轴 a，重力矩 ∝ −(a×f)_z = sinθe·cosφ·cosθr + cosθe·(cosψ·sinθr + sinψ·sinφ·cosθr)，
        φ = 肩俯仰外展角、θr = 肩滚转、ψ = 大臂角。读不到的关节按垂下 / 0° 算。"""
        o = others or {}
        r, ph = self.kin_shoulder(o)
        ua = math.radians(self.kin_ua_sign * (o.get("upper_arm") or 0.0) + self.kin_ua_offset)
        e = math.radians(th_abs + self.kin_elbow_offset)
        return (math.sin(e) * math.cos(ph) * math.cos(r)
                + math.cos(e) * (math.cos(ua) * math.sin(r) + math.sin(ua) * math.sin(ph) * math.cos(r)))

    def cos_factor(self, others: dict | None = None) -> float:
        """重力耦合系数 (1−frac) + frac·cos(另一个关节实测角 − grav_cos_zero)；没设耦合或读不到另一个关节时 1。"""
        if self.grav_cos_joint and others and others.get(self.grav_cos_joint) is not None:
            c = math.cos(math.radians(others[self.grav_cos_joint] - self.grav_cos_zero))
            return (1.0 - self.grav_cos_frac) + self.grav_cos_frac * c
        return 1.0

    def static(self, th_abs: float, others: dict | None = None) -> float:
        """只和位置有关的前馈（重力 + 回中负载），th_abs 为离机械零点的角度；others：{关节名: 离机械零点的实测角}。"""
        if self.grav_kin == "pitch":
            g = self.grav * self.pitch_factor(th_abs, others)
        elif self.grav_kin == "upper_arm":
            g = self.grav * self.ua_factor(th_abs, others)
        elif self.grav_kin:
            g = self.grav * self.kin_factor(th_abs, others)
        else:
            g = self.grav * math.sin(math.radians(th_abs - self.grav_zero)) * self.cos_factor(others)
        return g + self.spring * th_abs

    @property
    def active(self) -> bool:
        return bool(any(self.fric) or any(self.visc) or self.grav or self.spring or self.damp
                    or any(self.stiction) or self.kp or any(self.traj_stiction) or self.traj_kp or self.hold_assist or self.reset_i or any(self.fric_map) or self.i_cancel
                    or self.dither or self.i_free or self.soft_stop or self.overspeed_brake)


def load_ff_config(path) -> dict:
    """config/host_ff.json → {关节名: FFParams}。每个关节的 "ff" 字段是 FFParams 的参数。"""
    if not path or not Path(path).exists():
        return {}
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    out = {}
    for name, d in raw.items():
        if name.startswith("_") or not isinstance(d, dict) or "ff" not in d:
            continue
        kw = {k: tuple(float(x) for x in v) if isinstance(v, list) else v for k, v in d["ff"].items() if k not in ("fric_map", "spots")}
        if "spots" in d["ff"]:                 # [[中心, 半宽, 往正多推, 往负多推], …]
            kw["spots"] = tuple(tuple(float(x) for x in sp) for sp in d["ff"]["spots"])
        if "fric_map" in d["ff"]:
            fm = d["ff"]["fric_map"]
            kw["fric_map"] = tuple(tuple((float(a), float(b)) for a, b in fm.get(k, [])) for k in ("pos", "neg"))
        out[name] = FFParams(**kw)
    return out


def ff_from_args(base: FFParams, args) -> FFParams:
    """命令行给了的前馈参数覆盖 base（没给的保持 host_ff.json 里的值）。"""
    upd = {}
    for opt, key, conv in (("fric_ff", "fric", parse_pair), ("fric_ramp", "fric_ramp", float),
                           ("visc_ff", "visc", parse_pair), ("grav_ff", "grav", float),
                           ("grav_zero_deg", "grav_zero", float), ("spring_ff", "spring", float),
                           ("damp_ff", "damp", float), ("damp_window", "damp_window", float),
                           ("damp_max", "damp_max", float), ("stiction_ff", "stiction", parse_pair),
                           ("stick_window", "stick_window", float), ("stick_vel", "stick_vel", float),
                           ("stick_ramp", "stick_ramp", float),
                           ("kp_ff", "kp", float), ("hold_assist", "hold_assist", float), ("reset_i", "reset_i", bool),
                           ("dither", "dither", float), ("dither_zone", "dither_zone", parse_zone), ("dither_min_vref", "dither_min_vref", float),
                           ("overspeed_brake", "overspeed_brake", float), ("overspeed_band", "overspeed_band", float),
                           ("cruise_fade_vmin", "cruise_fade_vmin", float),
                           ("assist_brake", "assist_brake", float), ("i_free", "i_free", bool),
                           ("assist_boost", "assist_boost", float), ("assist_boost_accel", "assist_boost_accel", float),
                           ("stick_min_vref", "stick_min_vref", float), ("stall_accept", "stall_accept", float),
                           ("end_bias", "end_bias", parse_pair),
                           ("fric_map", "fric_map", parse_fric_map)):
        val = getattr(args, opt, None)
        if val is not None:
            upd[key] = conv(val)
    if getattr(args, "grav_cos", None) is not None:          # --grav-cos "shoulder_roll[:零角[:比例]]"，给 "" 关掉
        f = [x.strip() for x in args.grav_cos.split(":")]
        upd["grav_cos_joint"] = f[0]
        upd["grav_cos_zero"] = float(f[1]) if len(f) > 1 and f[1] else 0.0
        if len(f) > 2 and f[2]:
            upd["grav_cos_frac"] = float(f[2])
    return replace(base, **upd)


def check_ff(prm: FFParams, joint: proto.Joint) -> None:
    if max(prm.fric) > FRIC_FF_MAX or max(prm.stiction) > FRIC_FF_MAX:
        raise SystemExit(f"{joint.label}：摩擦/起步前馈不能超过 {FRIC_FF_MAX}")
    grav_max = 2 * FRIC_FF_MAX if prm.grav_kin else FRIC_FF_MAX      # 整臂姿态系数 |F| ≤ 1，总量另有 ff_max 限幅
    if abs(prm.grav) > grav_max:
        raise SystemExit(f"{joint.label}：重力前馈不能超过 {grav_max}")
    if prm.grav_cos_joint and prm.grav_cos_joint not in {j.name for j in proto.load_joints()}:
        raise SystemExit(f"{joint.label}：grav_cos_joint {prm.grav_cos_joint!r} 不是 joints.csv 里的关节名")
    if (prm.grav or prm.spring) and joint.zero_raw is None:
        raise SystemExit(f"{joint.label}：重力/回中前馈需要 joints.csv 里的 zero_raw（按离机械零点的角度算）")
    if prm.damp and not 0 < prm.damp <= 10:
        raise SystemExit(f"{joint.label}：阻尼取 0~10（PWM / (°/s)）")
    if prm.assist_boost and prm.assist_boost_accel <= 0:
        raise SystemExit(f"{joint.label}：assist_boost_accel 要 > 0")
    if not 0.0 <= prm.assist_brake <= 1.0:
        raise SystemExit(f"{joint.label}：assist_brake 取 0~1")
    if not 0.0 <= prm.assist_damp <= 1.0:
        raise SystemExit(f"{joint.label}：assist_damp 取 0~1")
    if prm.damp_lo and (not 0 < prm.damp_lo <= 10 or len(prm.damp_ramp) != 2 or prm.damp_ramp[0] >= prm.damp_ramp[1]):
        raise SystemExit(f"{joint.label}：damp_lo 取 0~10，damp_ramp 写成 下/上（°，下 < 上），例如 35/50")
    if len(prm.damp_load) != 2 or prm.damp_load[0] < 0 or (any(prm.damp_load) and prm.damp_load[0] >= prm.damp_load[1]):
        raise SystemExit(f"{joint.label}：damp_load 写成 下/上（PWM，0 ≤ 下 < 上），例如 450/650；0/0＝不看负载")
    if any(prm.damp_load) and not prm.damp_lo:
        raise SystemExit(f"{joint.label}：damp_load 要和 damp_lo 一起用")
    if prm.damp_lo and joint.zero_raw is None:
        raise SystemExit(f"{joint.label}：damp_lo 按离机械零点的角度算，需要 joints.csv 里的 zero_raw")
    for sp in prm.spots:
        if len(sp) != 4 or sp[1] <= 0 or not (0 <= sp[2] <= SPOT_MAX and 0 <= sp[3] <= SPOT_MAX):
            raise SystemExit(f"{joint.label}：spots 每个卡点写 中心:半宽:往正多推:往负多推（半宽 > 0，多推 0~{SPOT_MAX}），看不懂：{sp}")
    if prm.spots and joint.zero_raw is None:
        raise SystemExit(f"{joint.label}：spots 按离机械零点的角度算，需要 joints.csv 里的 zero_raw")
    if prm.dither and not 0 < prm.dither <= DITHER_MAX:
        raise SystemExit(f"{joint.label}：抖动幅值取 0~{DITHER_MAX}")
    if prm.dither_zone and (len(prm.dither_zone) != 2 or prm.dither_zone[0] >= prm.dither_zone[1]):
        raise SystemExit(f"{joint.label}：抖动区写成 \"下,上\"（°，离机械零点），例如 \"3,35\"")
    if prm.dither_zone and joint.zero_raw is None:
        raise SystemExit(f"{joint.label}：抖动区按离机械零点的角度算，需要 joints.csv 里的 zero_raw")
    if prm.kp and not 0 < prm.kp <= 100:
        raise SystemExit(f"{joint.label}：位置项取 0~100（PWM / °）")
    if prm.traj_kp and not 0 < prm.traj_kp <= 100:
        raise SystemExit(f"{joint.label}：连续轨迹位置项取 0~100（PWM / °）")
    if any(prm.traj_stiction) and max(prm.traj_stiction) > 2000:
        raise SystemExit(f"{joint.label}：连续轨迹起步力取 0~2000")
    if not 0 <= prm.traj_progress <= 0.2 or not 0 <= prm.traj_progress_confirm <= 0.2:
        raise SystemExit(f"{joint.label}：traj_progress（时间常数）和 traj_progress_confirm 取 0~0.2 s")
    if any(prm.traj_progress_span) and not 0 <= prm.traj_progress_span[0] < prm.traj_progress_span[1]:
        raise SystemExit(f"{joint.label}：traj_progress_span 写成 起/止（s，从连续轨迹开始算，起 < 止），例如 2.9/34.3")
    if not 0 <= prm.traj_lock_move <= 2:
        raise SystemExit(f"{joint.label}：traj_lock_move 取 0~2°（走出不到它就撤的加力不进锁定；0 = 关）")
    if prm.traj_lockout and not 0.005 <= prm.traj_lockout <= 0.5:
        raise SystemExit(f"{joint.label}：traj_lockout 取 0（用原来的 {STICK_LOCKOUT:g} s）或 0.005~0.5 s")
    if prm.grav_kin and prm.grav_kin not in ("elbow", "pitch", "upper_arm"):
        raise SystemExit(f"{joint.label}：grav_kin 只支持 \"elbow\"、\"pitch\"、\"upper_arm\"")
    if prm.grav_kin and joint.zero_raw is None:
        raise SystemExit(f"{joint.label}：grav_kin 需要 joints.csv 里的 zero_raw")
    if not 0.0 <= prm.cruise_fade_min <= 1.0:
        raise SystemExit(f"{joint.label}：cruise_fade_min 取 0~1")
    if prm.overspeed_brake < 0 or prm.overspeed_band < 0:
        raise SystemExit(f"{joint.label}：overspeed_brake、overspeed_band 不能为负")
    if not 0 < prm.ff_max <= 4000:
        raise SystemExit(f"{joint.label}：ff_max 取 0~4000（PWM 满量程 5999）")
    if prm.hold_assist and prm.hold_assist < 2 * STICK_LAG:
        raise SystemExit(f"{joint.label}：停住补偿门限至少 {2 * STICK_LAG:g}°")


def describe_ff(prm: FFParams) -> list:
    out = []
    if any(prm.fric):
        out.append(f"摩擦 +{prm.fric[0]:g}/-{prm.fric[1]:g}" + (f"（低于 {prm.fric_ramp:g}°/s 渐变）" if prm.fric_ramp else "")
                   + (f"（匀速{'≥%g°/s' % prm.cruise_fade_vmin if prm.cruise_fade_vmin > prm.fric_ramp else ''}时超前最多减到 {prm.cruise_fade_min:.0%}）"
                      if prm.cruise_fade_min else ""))
    if any(prm.visc):
        out.append(f"速度项 {prm.visc[0]:g}/{prm.visc[1]:g}×v")
    if prm.grav and prm.grav_kin == "pitch":
        out.append(f"重力 {prm.grav:g}×整臂姿态系数（含前臂绕肘 β={prm.kin_beta:g}）")
    elif prm.grav and prm.grav_kin:
        out.append(f"重力 {prm.grav:g}×整臂姿态系数")
    elif prm.grav:
        out.append(f"重力 {prm.grav:g}·sin(θ{-prm.grav_zero:+g}°)"
                   + (f"·({1 - prm.grav_cos_frac:.2f}+{prm.grav_cos_frac:.2f}·cos({prm.grav_cos_joint}{-prm.grav_cos_zero:+g}°))"
                      if prm.grav_cos_joint else ""))
    if prm.spring:
        out.append(f"回中 {prm.spring:g}×θ")
    if prm.i_cancel:
        out.append(f"抵消反向漂的固件积分（≤{prm.i_cancel:g}）")
    if prm.damp:
        out.append(f"阻尼 {prm.damp:g}（{prm.damp_window*1e3:.0f} ms 拟合，限 ±{prm.damp_max:g}）"
                   + (f"，{prm.damp_ramp[0]:g}° 以下用 {prm.damp_lo:g}、到 {prm.damp_ramp[1]:g}° 渐变" if prm.damp_lo else "")
                   + (f"，重力负载 {prm.damp_load[0]:g} 以下也用 {prm.damp_lo:g}、到 {prm.damp_load[1]:g} 渐变" if prm.damp_lo and any(prm.damp_load) else ""))
    if prm.overspeed_brake:
        out.append(f"超速刹车 {prm.overspeed_brake:g}×(超出参考 −{prm.overspeed_band:g}°/s)（限 {OVERSPEED_BRAKE_MAX}）")
    if any(prm.stiction):
        out.append(f"起步补偿 +{prm.stiction[0]:g}/-{prm.stiction[1]:g}（{prm.stick_window*1e3:.0f} ms、<{prm.stick_vel:g}°/s 算卡住"
                   + (f"，{prm.stick_ramp:g} s 渐增）" if prm.stick_ramp else "）"))
    if prm.i_free:
        out.append("运动中每帧清固件积分（V_ff 改由 PWM_ff 补）")
    if prm.i_carry:
        out.append(f"清积分时把积分转进前馈、{prm.i_carry:g} s 内减到 0")
    if prm.assist_boost:
        out.append(f"重力顺着运动拉的移动提速到 {prm.assist_boost:g}°/s（加速度最多 {prm.assist_boost_accel:g}）")
    if prm.damp and prm.assist_brake < 1.0:
        out.append(f"重力顺着运动拉时阻尼刹车 ×{prm.assist_brake:g}")
    if prm.damp and prm.assist_damp < 1.0:
        out.append(f"重力顺着运动拉时阻尼（推和刹）×{prm.assist_damp:g}")
    if prm.dither:
        z = f"{prm.dither_zone[0]:+g}~{prm.dither_zone[1]:+g}°" if prm.dither_zone else "全程"
        out.append(f"抖动 ±{prm.dither:g}（{z}，参考在动" + (f"且 ≥{prm.dither_min_vref:g}°/s" if prm.dither_min_vref else "") + "时每帧换号）")
    if prm.soft_stop:
        out.append(f"终点软停止（冲过目标 ≤{prm.soft_stop:g}° 就地停下、不拉回）")
    if prm.stick_min_vref:
        out.append(f"参考低于 {prm.stick_min_vref:g}°/s 不加起步力")
    if prm.stall_accept:
        out.append(f"到终点停住且差 <{prm.stall_accept:g}° 就不再推")
    if any(prm.end_bias):
        out.append(f"目标多给 +{prm.end_bias[0]:g}/-{prm.end_bias[1]:g}°")
    if prm.kp:
        out.append(f"位置项 {prm.kp:g}×误差")
    if any(prm.traj_stiction) or prm.traj_kp:
        tr = []
        if any(prm.traj_stiction):
            tr.append(f"起步补偿 +{prm.traj_stiction[0]:g}/-{prm.traj_stiction[1]:g}"
                      + (f"（{prm.traj_stick_ramp:g} s 渐增）" if prm.traj_stick_ramp else ""))
        if prm.traj_kp:
            tr.append(f"位置项 {prm.traj_kp:g}×误差")
        out.append("连续轨迹参考在走时：" + "、".join(tr))
    if prm.traj_release:
        out.append(f"连续轨迹起步力撤力：走出 {TRAJ_REL_MOVE:g}° 且落后收敛 {TRAJ_REL_CONV:g}°、换向、越过目标就撤")
    if prm.traj_progress:
        out.append(f"连续轨迹进度判据判卡（τ {prm.traj_progress * 1e3:g} ms、确认 {prm.traj_progress_confirm * 1e3:g} ms"
                   + (f"，只在轨迹的 {prm.traj_progress_span[0]:g}～{prm.traj_progress_span[1]:g} s" if any(prm.traj_progress_span) else "") + "）")
    if prm.traj_lock_move:
        out.append(f"连续轨迹起步力没把关节带动（走出 < {prm.traj_lock_move:g}°）就撤时不锁定")
    if prm.traj_lockout:
        out.append(f"连续轨迹参考在走时起步力撤掉后锁定 {prm.traj_lockout * 1e3:g} ms")
    if prm.traj_observe:
        out.append("连续轨迹记录救援状态（只记录）")
    if prm.hold_assist:
        out.append(f"停住补偿 >{prm.hold_assist:g}°")
    if any(prm.fric_map):
        for tbl, lab in zip(prm.fric_map, ("往正", "往负")):
            if tbl:
                peak = max(tbl, key=lambda x: abs(x[1]))
                out.append(f"位置摩擦表（{lab}）{tbl[0][0]:g}~{tbl[-1][0]:g}°，最大 {peak[1]:+g}@{peak[0]:g}°")
        if prm.map_cos and prm.grav_cos_joint:
            out.append(f"位置摩擦表随 {prm.grav_cos_joint} 的重力耦合缩放")
    if prm.spots:
        out.append("卡点多推 " + "、".join(f"{c:g}±{hw:g}°（往正 +{up:g} / 往负 +{dn:g}）" for c, hw, up, dn in prm.spots))
    if prm.grav_kin == "elbow" or (prm.grav_kin == "upper_arm" and any(prm.kin_fric)):
        out.append(f"重力按整臂姿态算（{prm.grav_kin}，随负载摩擦 抬 {prm.kin_fric[0]:g} / 放 {prm.kin_fric[1]:g} ×|系数|"
                   + (("，附加摩擦和位置表 ×|cos外展·cos滚转|" if prm.kin_map_scale else "，附加摩擦 ×|cos外展·cos滚转|（位置表不缩放）")
                      if prm.kin_hang_scale else "")
                   + ("，常数摩擦按抬/放选" if prm.kin_lift_const else "")
                   + (f"，常数摩擦随姿态降到 {prm.kin_const_base:g}" if prm.kin_const_base and prm.kin_hang_scale else "")
                   + (f"，过零 |F|<{prm.kin_lash_band:g} 时多推 {prm.kin_lash:g}" if prm.kin_lash else "") + "）")
    if prm.reset_i:
        out.append("每段清积分")
    if prm.ff_max != FF_TOTAL_MAX:
        out.append(f"前馈限幅 ±{prm.ff_max:g}")
    return out


def id_text(j: proto.Joint) -> str:
    """回包 ID（共用一块板的关节加上字节范围，如 0x403[8:16]）。"""
    return f"0x{j.rx_id:03X}" + (f"[{j.fb_offset}:{j.fb_offset + 8}]" if j.fb_offset else "")


HOME_TO: dict = {}             # --home-to：{关节名: 回零目标角}，代替机械零点（要在 joints.csv 限位内各留 LIMIT_MARGIN_DEG）


def home_deg(joint: proto.Joint) -> float:
    """回零的目标角：机械零点；零点在限位上（如肘 0~90°）时取限位内留余量的最近点；--home-to 给了就用它。"""
    if joint.name in HOME_TO:
        return HOME_TO[joint.name]
    lo = joint.min_deg + LIMIT_MARGIN_DEG if joint.min_deg is not None else -math.inf
    hi = joint.max_deg - LIMIT_MARGIN_DEG if joint.max_deg is not None else math.inf
    return min(max(0.0, lo), hi)


def seated_pose_plan(pose, by_name, test_joint, pose_move):
    """--seated（机器人坐着，大腿水平朝前）：--pose 的去、回顺序，不让折着的前臂扫过大腿。
    去：肩俯仰先抬到 ≥ SEATED_PITCH → 肘、大臂、小臂（和 ±SEATED_ROLL 以内的肩滚转）到姿态 → 肩俯仰到姿态 → 超出 ±SEATED_ROLL 的肩滚转；
    回：超出 ±SEATED_ROLL 的肩滚转先收回 → 肩俯仰回到 ≥ SEATED_PITCH → 肘、大臂、小臂（含被测关节）回零 → 肩滚转回零 → 肩俯仰回零。"""
    base = lambda n: by_name[n].base_name
    tn = test_joint.name
    fold = [n for n in pose if base(n) in ("elbow", "upper_arm", "forearm")]
    rolls = [n for n in pose if base(n) == "shoulder_roll"]
    far = [n for n in rolls if abs(pose[n]) > SEATED_ROLL]
    near = [n for n in rolls if n not in far]
    pitches = [n for n in pose if base(n) == "shoulder_pitch"]
    tp = [tn] if base(tn) == "shoulder_pitch" else []
    lab = lambda ns, f: "、".join(f"{by_name[n].label} {f(n):+g}°" for n in ns)
    pre, post = [], []
    up = [n for n in pitches + tp if fold]
    if up:
        pre.append(Together([pose_move(n, max(SEATED_PITCH, pose.get(n, SEATED_PITCH))) for n in up],
                            "坐着：先抬肩俯仰 " + lab(up, lambda n: max(SEATED_PITCH, pose.get(n, SEATED_PITCH)))))
    if fold or near:
        pre.append(Together([pose_move(n, pose[n]) for n in fold + near], "移到姿态 " + lab(fold + near, lambda n: pose[n])))
    if pitches:
        pre.append(Together([pose_move(n, pose[n]) for n in pitches], "移到姿态 " + lab(pitches, lambda n: pose[n])))
    if far:
        pre.append(Together([pose_move(n, pose[n]) for n in far], "移到姿态 " + lab(far, lambda n: pose[n])))
    if far:
        post.append(Together([pose_move(n, math.copysign(SEATED_ROLL, pose[n])) for n in far], "坐着：肩滚转先收到 ±30° " +
                             "、".join(by_name[n].label for n in far)))
    if up:
        post.append(Together([pose_move(n, SEATED_PITCH) if n in tp or pose[n] < SEATED_PITCH else pose_move(n, pose[n]) for n in up],
                             "坐着：肩俯仰到 ≥ " + f"{SEATED_PITCH:g}°"))
    back = fold + ([tn] if base(tn) in ("elbow", "upper_arm", "forearm") and tn not in fold else [])
    if back:
        post.append(Together([pose_move(n, home_deg(by_name[n])) for n in back], "回到零点 " + "、".join(by_name[n].label for n in back)))
    if rolls:
        post.append(Together([pose_move(n, home_deg(by_name[n])) for n in rolls], "回到零点 " + "、".join(by_name[n].label for n in rolls)))
    if pitches:
        post.append(Together([pose_move(n, home_deg(by_name[n])) for n in pitches], "回到零点 " + "、".join(by_name[n].label for n in pitches)))
    return pre, post


def fw_pwm(fb: proto.Feedback, joint: proto.Joint, pwm_ff: int) -> int:
    """按当前固件复原输出 PWM：PI 用 int64 乘法、输出饱和到 int16，再加 PWM_ff，限幅 ±5999。"""
    pi = max(proto.INT16_MIN, min(proto.INT16_MAX, ((fb.pi_error * joint.fw_spd_kp) >> 20) + fb.pi_integral))
    return max(-5999, min(5999, pi + pwm_ff))


def progress_stuck(rt, tau, confirm, p, v, pos, now, log, lock=STICK_LOCKOUT) -> bool:
    """“进度”判据（连续轨迹，每帧调一次）：参考过一阶惯性（时间常数 tau）当预期位置；往回看一个窗（参考走 1.5° 的时间，
    0.06～0.30 s），预期沿运动方向走了 ≥ 1°、实际走的不到它的三成、实际比预期落后 > 0.5° 算条件满足；连续满足 confirm 秒
    算触发，条件不满足就撤，撤后 lock 秒内不再触发。方向取参考运动方向。返回现在是否触发着。"""
    dt = now - rt.prog_t if rt.prog_t is not None else -1.0
    rt.prog_t = now
    if rt.prog_xm is None or dt <= 0 or dt > 0.1:          # 刚进连续轨迹 / 中间断过：重新开始
        rt.prog_xm = p
        rt.prog_hist.clear()
        rt.prog_since, rt.prog_on = None, False
    else:
        rt.prog_xm += (p - rt.prog_xm) * (1.0 - math.exp(-dt / tau))
    rt.prog_hist.append((now, pos, rt.prog_xm))
    cond = False
    if abs(v) >= TRAJ_RESCUE_VMIN:
        s = 1 if v > 0 else -1
        w = min(0.30, max(0.06, 1.5 / abs(v)))
        old = next((h for h in reversed(rt.prog_hist) if now - h[0] >= w), None)
        if old is not None:
            d_exp, d_act = (rt.prog_xm - old[2]) * s, (pos - old[1]) * s
            cond = d_exp >= 1.0 and d_act < 0.3 * d_exp and (rt.prog_xm - pos) * s > 0.5
        if cond:
            rt.prog_dir = s
    if cond:
        if not rt.prog_on and now >= rt.prog_lock:
            if rt.prog_since is None:
                rt.prog_since = now
            if now - rt.prog_since >= confirm:
                rt.prog_on = True
                if log:
                    rt.dbg_events.append((now, "cand_on", {"dir": rt.prog_dir, "lag": round(p - pos, 2), "vref": round(v, 1)}))
    else:
        if rt.prog_on:
            rt.prog_on, rt.prog_lock = False, now + lock
            if log:
                rt.dbg_events.append((now, "cand_off", {"lag": round(p - pos, 2)}))
        rt.prog_since = None
    return rt.prog_on


def joint_ff(rt, prm: FFParams, p, v, lag, now, final, others=None) -> float:
    """一个关节这一帧的 PWM_ff。p/v：参考角（测试坐标）和参考速度 °/s；lag = 参考 - 实际（°）；
    final：最后保持段（不加阻尼、位置项、停住补偿，工具退出后留在下位机里的只有重力/回中项）。"""
    if v != 0:
        rt.last_move_t = now
    th_meas = None if rt.origin_deg is None else p - lag - rt.base_deg + rt.origin_deg   # 实测角（离机械零点）
    # 摩擦项方向：参考在动按参考方向；参考刚停下 ARRIVE_SEC 内按上一段方向（关节可能还没到）
    if v != 0:
        vdir = 1 if v > 0 else -1
        rt.last_dir = vdir
        rt.arrived = False
    elif now - rt.last_move_t < ARRIVE_SEC and not rt.arrived:
        vdir = rt.last_dir
        if lag * vdir <= ARRIVE_DONE:          # 到了（或已越过）：这一段不再推，免得越过后又被推回来来回找位置
            rt.arrived = True
            vdir = 0
        elif prm.stall_accept and lag * vdir < prm.stall_accept:
            v_st, pp = rt.speed_dps(prm.stick_window), rt.spread_deg(prm.stick_window)
            if v_st is not None and abs(v_st) < prm.stick_vel and pp is not None and pp < STICK_STILL_PP:
                rt.arrived = True               # 停住了、差得不多：接受，不再推（硬推冲开会弹）
                vdir = 0
    else:
        vdir = 0
    # 渐变看“到没到”：低速时按 |v| + ARRIVE_GAIN×(沿运动方向的落后量) 渐变——还落后就继续给摩擦推到位，
    # 已冲到参考前面就提前减小；参考停下时摩擦不再一下撤掉（10-19 肩俯仰到终点前 3° 被静摩擦咬住、往回滑）
    if prm.fric_ramp > 0:
        fade = max(0.0, min(1.0, (abs(v) + ARRIVE_GAIN * lag * vdir) / prm.fric_ramp))
        if prm.cruise_fade_min and abs(v) >= max(prm.fric_ramp, prm.cruise_fade_vmin):
            fade = max(fade, prm.cruise_fade_min)
    else:
        fade = 1.0 if v != 0 else 0.0
    extra = prm.fric_extra(th_meas, vdir, others) if ((any(prm.fric_map) or prm.grav_kin) and th_meas is not None) else 0.0
    if prm.spots and th_meas is not None:
        extra += prm.spot_extra(th_meas, vdir)
    ff = (vdir * prm.const_fric(vdir, th_meas, others) + vdir * extra) * fade         + (prm.visc[0] if v > 0 else prm.visc[1]) * v
    s_static = 0.0                   # 需要的静态 PWM（重力 + 回中）；正 = 负载往负方向拉
    if (prm.grav or prm.spring) and rt.origin_deg is not None:
        s_static = prm.static(p - rt.base_deg + rt.origin_deg, others)
        ff += s_static
    # 区内抖动：每帧换号的 ±dither（100 Hz 方波）让卡涩处的齿面/线缆一直有微动，静摩擦和动摩擦的落差变小；
    # 平均为 0，10 ms 阻尼拟合窗正好一整个周期，阻尼项看不到它
    if prm.dither and v != 0 and abs(v) >= prm.dither_min_vref and not final:
        if not prm.dither_zone:
            w = 1.0
        elif th_meas is None:
            w = 0.0
        else:
            lo, hi = prm.dither_zone
            w = max(0.0, min(1.0, (th_meas - lo) / DITHER_EDGE + 1.0, (hi - th_meas) / DITHER_EDGE + 1.0))
        rt.dither_sign = -rt.dither_sign
        ff += rt.dither_sign * prm.dither * w
    # 固件积分往运动反方向漂（正误差 < 2^20/ki 不积分、负误差每拍至少 -1）时用 PWM_ff 抵消它；方向一致时不管
    if prm.i_cancel > 0 and vdir != 0 and not final and rt.fb is not None and rt.fb.pi_integral * vdir < 0:
        ff += max(-prm.i_cancel, min(prm.i_cancel, -rt.fb.pi_integral))
    # 主动阻尼只在参考在动时（及停下后 DAMP_AFTER_MOVE 秒内，帮自己的停止刹车）加：被保持的关节被别的关节甩动时，
    # 40 ms 拟合速度在 8～10 Hz 下滞后约 90°，阻尼反而往里送能量（2026-10-17 20:35、10-19 11:33 两次把保持在
    # +10° 的肘越甩越大，直到被中止）
    if prm.damp and not final and now - rt.last_move_t < DAMP_AFTER_MOVE:
        v_meas = rt.speed_dps(prm.damp_window)
        if v_meas is not None:
            gain = prm.damp
            if prm.damp_lo > 0 and th_meas is not None:      # 肘接近伸直、或重力负载小（齿轮间隙没被压住）时用小阻尼，否则用 damp
                w = max(0.0, min(1.0, (th_meas - prm.damp_ramp[0]) / (prm.damp_ramp[1] - prm.damp_ramp[0])))
                if prm.damp_load[1] > prm.damp_load[0]:
                    w = min(w, max(0.0, min(1.0, (abs(s_static) - prm.damp_load[0]) / (prm.damp_load[1] - prm.damp_load[0]))))
                gain = prm.damp_lo + (prm.damp - prm.damp_lo) * w
            dterm = max(-prm.damp_max, min(prm.damp_max, -gain * (v_meas - v)))
            # 重力顺着运动方向拉（assist > 0）时减小刹车：按 assist 从 ASSIST_LO 到 ASSIST_HI PWM 渐变到 assist_brake 倍
            if prm.assist_brake < 1.0 and v != 0 and dterm * v < 0:
                assist = -s_static * (1 if v > 0 else -1)
                w = max(0.0, min(1.0, (assist - ASSIST_LO) / (ASSIST_HI - ASSIST_LO)))
                dterm *= 1.0 - w * (1.0 - prm.assist_brake)
            # assist_damp：重力顺着运动方向拉时整个阻尼项（推和刹）一起减小；参考刚停下时按上一段的方向
            if prm.assist_damp < 1.0:
                sd = (1 if v > 0 else -1) if v != 0 else rt.last_dir
                if sd:
                    w = max(0.0, min(1.0, (-s_static * sd - ASSIST_LO) / (ASSIST_HI - ASSIST_LO)))
                    dterm *= 1.0 - w * (1.0 - prm.assist_damp)
            ff += dterm
    # 超速刹车：冲开后追落后量时速度远超参考，只在超出 overspeed_band 以后按超出量往回刹（参考刚停下时按上一段方向）
    if prm.overspeed_brake and not final and now - rt.last_move_t < DAMP_AFTER_MOVE:
        sd = (1 if v > 0 else -1) if v != 0 else rt.last_dir
        v_meas = rt.speed_dps(prm.damp_window)
        if sd and v_meas is not None:
            over = sd * (v_meas - v) - prm.overspeed_band
            if over > 0:
                ff -= sd * min(OVERSPEED_BRAKE_MAX, prm.overspeed_brake * over)
    if any(prm.stiction) or any(prm.traj_stiction) or prm.hold_assist:   # 关节落后且卡住：加起步力（带延时和锁定）
        v_st = rt.speed_dps(prm.stick_window)
        # 运动中按参考方向；停住时（hold_assist）落后超过门限就按误差方向推；最后保持段不推
        if v != 0 and abs(v) >= prm.stick_min_vref:
            sdir = 1 if v > 0 else -1
        elif v != 0 and not rt.traj:
            sdir = 0                            # 减速到终点的最后一段：不加起步力
        # 连续轨迹里参考慢不是终点：落后超过停住补偿门限就按落后方向推（同停住时）
        elif prm.hold_assist and abs(lag) > prm.hold_assist and not final:
            sdir = 1 if lag > 0 else -1
        else:
            sdir = 0
        pp = rt.spread_deg(prm.stick_window)          # 窗口内位置峰峰：真卡住时只有编码器噪声；来回抖时窗口平均速度也≈0，但峰峰很大
        stuck_now = (sdir != 0 and lag * sdir > 0 and abs(lag) > STICK_LAG
                     and v_st is not None and abs(v_st) < prm.stick_vel and pp is not None and pp < STICK_STILL_PP)
        # 连续轨迹里参考在走：落后超过 TRAJ_RESCUE_LAG、实际速度不到参考一半也算卡住（卡住时原地 ±0.4° 抖，峰峰过 0.8° 就判不出来：
        # 第二只肘 2026-11-06 17:27 在 91° 卡 0.15 s、落后 13°）
        if (not stuck_now and rt.traj and abs(v) >= TRAJ_RESCUE_VMIN and sdir * v > 0 and lag * sdir > TRAJ_RESCUE_LAG
                and v_st is not None and v_st * sdir < 0.5 * abs(v)):
            stuck_now = True
        # “进度”判据：traj_observe 只算、只记；traj_progress > 0 才参与判卡（方向取参考运动方向，自己有确认时间，不再等 STICK_ON_DELAY）
        by_prog = False
        if rt.traj and (prm.traj_observe or prm.traj_progress > 0):
            cand = progress_stuck(rt, prm.traj_progress or TRAJ_PROG_TAU, prm.traj_progress_confirm, p, v, p - lag, now, prm.traj_observe,
                                  prm.traj_lockout or STICK_LOCKOUT)
            in_span = not any(prm.traj_progress_span) or prm.traj_progress_span[0] <= rt.traj_t <= prm.traj_progress_span[1]
            if prm.traj_progress > 0 and in_span and cand and not stuck_now and v * rt.prog_dir > 0 and not final:
                sdir, stuck_now, by_prog = rt.prog_dir, True, True
        rt.dbg_stick_pwm = 0.0
        if not stuck_now:
            if rt.stick_on:
                mv = (p - lag - rt.stick_p0) * rt.stick_dir
                moving = rt.traj and abs(v) >= TRAJ_RESCUE_VMIN and v * rt.stick_dir > 0    # 连续轨迹里参考还在往加力方向走
                # traj_lock_move：关节没被带动就撤的，不进锁定（“进度”判据这一帧刚上的锁定也免掉）；traj_lockout：锁定时间
                nolock = prm.traj_lock_move > 0 and moving and mv < prm.traj_lock_move
                lockout = prm.traj_lockout if prm.traj_lockout > 0 and moving else STICK_LOCKOUT
                rt.stick_on, rt.stick_lock_until = False, now if nolock else now + lockout
                if nolock:
                    rt.prog_lock = now
                if prm.traj_observe and rt.traj:
                    rt.dbg_events.append((now, "stick_off", {"why": "判据不再满足", "lag": round(lag, 2), "moved": round(mv, 2),
                                                             **({"nolock": 1} if nolock else {})}))
            rt.stuck_since = None
        elif not rt.stick_on and now >= rt.stick_lock_until:
            rt.stuck_since = rt.stuck_since or now
            rt.stick_on = now - rt.stuck_since >= (0.0 if by_prog else STICK_ON_DELAY)
            if rt.stick_on:
                rt.stick_t0 = now
                rt.stick_p0, rt.stick_lag_peak, rt.stick_dir = p - lag, lag * sdir, sdir
                if prm.traj_observe and rt.traj:
                    rt.dbg_events.append((now, "stick_on", {"by": "进度" if by_prog else "现用", "dir": sdir, "lag": round(lag, 2),
                                                            "vref": round(v, 1)}))
        # traj_release：连续轨迹里参考在走时，起步力加上以后沿原方向走出一点、落后开始收敛就撤；换向或越过当拍目标也撤
        if rt.stick_on and prm.traj_release and rt.traj and v != 0:
            sd0 = rt.stick_dir
            lagd, mv = lag * sd0, (p - lag - rt.stick_p0) * sd0
            rt.stick_lag_peak = max(rt.stick_lag_peak, lagd)
            why = ("参考换向" if v * sd0 < 0 else "越过当拍目标" if lagd <= 0 else
                   "走出且落后收敛" if mv > TRAJ_REL_MOVE and lagd < rt.stick_lag_peak - TRAJ_REL_CONV else None)
            if why:
                lockout = prm.traj_lockout if prm.traj_lockout > 0 and abs(v) >= TRAJ_RESCUE_VMIN and v * sd0 > 0 else STICK_LOCKOUT
                rt.stick_on, rt.stick_lock_until, rt.stuck_since = False, now + lockout, None
                if prm.traj_observe:
                    rt.dbg_events.append((now, "stick_off", {"why": why, "lag": round(lag, 2), "moved": round(mv, 2)}))
        if rt.stick_on and sdir != 0:
            in_traj = rt.traj and abs(v) >= TRAJ_RESCUE_VMIN and sdir * v > 0   # 连续轨迹里参考在走、落后在运动方向上：用 traj_*
            st = prm.traj_stiction if in_traj and any(prm.traj_stiction) else prm.stiction
            sr_ = prm.traj_stick_ramp if in_traj and prm.traj_stick_ramp > 0 else prm.stick_ramp
            ramp = min(1.0, (now - rt.stick_t0) / sr_) if sr_ > 0 else 1.0
            ff += (st[0] if sdir > 0 else -st[1]) * ramp
            rt.dbg_stick_pwm = (st[0] if sdir > 0 else -st[1]) * ramp
            if v == 0:                                # 停住时摩擦项本来是 0，这里一起补上（含位置表，同样渐增）
                ff += sdir * prm.const_fric(sdir, th_meas, others) * ramp
                if (any(prm.fric_map) or prm.grav_kin) and th_meas is not None:
                    ff += sdir * prm.fric_extra(th_meas, sdir, others) * ramp
    kp = prm.traj_kp if rt.traj and abs(v) >= TRAJ_RESCUE_VMIN and lag * v > 0 and prm.traj_kp else prm.kp
    if kp and not final:
        ff += max(-KP_FF_MAX, min(KP_FF_MAX, kp * lag))
    return ff


class Refused(Exception):
    """开始运动前发现条件不满足：什么都没动，关节保持在上电位置。"""


# ---------------------------------------------------------------- 参考轨迹
# 角度用各关节的"测试坐标"：回零的关节相对机械零点，不回零的相对上电位置。
# 每段 start(now, refs) 拿到各关节当前参考（°）；sample(now, pos) 拿到各关节实际位置（°），
# 返回 ({reply_id: (参考°, 速度°/s)}, 本段是否结束)。没出现在返回值里的关节保持原参考、V_ff = 0。
# goals = 本段结束时各关节的参考。

class Step:
    def __init__(self, rid, target, hold):
        self.rid, self.target, self.hold = rid, target, hold
        self.label = f"阶跃到 {target:+g}°"
        self.goals = {rid: target}

    def start(self, now, refs):
        self.t0 = now

    def sample(self, now, pos):
        return {self.rid: (self.target, 0.0)}, now - self.t0 >= self.hold


class Move:
    """梯形速度从当前参考移到 target；速度 speed °/s，加速度 accel °/s²。
    smooth：加减速段用平滑曲线（加速度从 0 渐升到峰值 accel 再回 0，不突变），起停冲击小。
    leash（°）：参考领先实际位置超过它就原地等关节跟上（回零用；测试用的 Move 严格按时间走）。"""

    def __init__(self, rid, target, speed, accel, label=None, leash=None, smooth=False):
        self.rid, self.target, self.speed, self.accel, self.leash = rid, target, abs(speed), abs(accel), leash
        self.smooth = smooth
        self.label = label or f"以 {speed:g}°/s 移到 {target:+g}°"
        self.goals = {rid: target}
        self.boosted = False            # 被自动提速过（同步时不再被拉慢）
        self.biased = False             # 目标已按 end_bias 多给过

    def start(self, now, refs):
        if MOVE_HOOK is not None and not (self.boosted and self.biased):
            MOVE_HOOK(self, refs)
        self.last, self.tau = now, 0.0
        self.wait_since = None          # 牵引模式下参考开始原地等关节的时刻
        self.p0 = self.p = refs[self.rid]
        d = abs(self.target - self.p0)
        self.sign = 1.0 if self.target >= self.p0 else -1.0
        if d < 1e-9:
            self.ta = self.tf = self.vp = 0.0
            return
        if self.smooth:        # 平均加速度是峰值的一半：加速段时间 2vp/a，走 vp²/a
            vp = min(self.speed, math.sqrt(d * self.accel / 2))
            self.ta = 2 * vp / self.accel
        else:
            vp = min(self.speed, math.sqrt(d * self.accel))
            self.ta = vp / self.accel
        self.vp = vp
        self.tf = (d - vp * self.ta) / vp if vp > 0 else 0.0

    def ramp(self, t):
        """加速段 t 秒时走过的距离和速度（0 ≤ t ≤ ta）。"""
        ta, vp = self.ta, self.vp
        if not self.smooth:
            return 0.5 * vp / ta * t * t, vp / ta * t
        w = 2 * math.pi / ta
        return vp * (t * t / (2 * ta) + (math.cos(w * t) - 1) / (w * w * ta)), vp * (t / ta - math.sin(w * t) / (2 * math.pi))

    def profile(self, t):
        ta, tf, vp = self.ta, self.tf, self.vp
        if vp == 0.0 or t >= 2 * ta + tf:
            return self.target, 0.0, True
        sa = 0.5 * vp * ta                      # 加速段总距离
        if t < ta:
            s, v = self.ramp(t)
        elif t < ta + tf:
            s, v = sa + vp * (t - ta), vp
        else:
            r = t - ta - tf
            sr, vr = self.ramp(r)
            s, v = sa + vp * tf + vp * r - sr, vp - vr
        return self.p0 + self.sign * s, self.sign * v, False

    def sample(self, now, pos):
        dt, self.last = now - self.last, now
        off = self.p - pos[self.rid]
        # 只在关节落后时等；关节冲到参考前面时参考照走（11-05 第四只大臂回上电位置：冲到前面 5°，参考原地等 3.8 s，
        # 位置项把它往回拉、松开又冲出去，来回振荡中止）
        if self.leash is not None and abs(off) > self.leash and not (self.vp > 0 and self.sign * off < 0):
            self.wait_since = self.wait_since or now
            return {self.rid: (self.p, 0.0)}, False
        self.wait_since = None
        self.tau += dt
        self.p, v, done = self.profile(self.tau)
        return {self.rid: (self.p, v)}, done


class Together:
    """几个关节同时各走各的 Move，全部走完才结束（回零 / 回上电位置 / 多关节测试）。
    homing=True：牵引回零（放宽跟踪误差、查推不动、打印进度）；多关节测试的段为 False，按普通测试检查。"""

    def __init__(self, moves, label, homing=False, sync=False):
        self.moves, self.label, self.homing, self.sync = moves, label, homing, sync
        self.goals = {m.rid: m.target for m in moves}

    def start(self, now, refs):
        for m in self.moves:
            m.start(now, refs)
        if self.sync:
            # 同步：最慢的关节定总时间 T，其余关节降低匀速段速度，使大家同时出发、同时到达（加速度不变）。
            # 平滑曲线时 T = 2v/a + d/v，否则 T = v/a + d/v；解 k·v² − aT·v + a·d = 0 取小根
            dur = {id(m): 2 * m.ta + m.tf for m in self.moves}
            T = max(dur.values(), default=0.0)
            for m in self.moves:
                d = abs(m.target - m.p0)
                if d < 1e-9 or dur[id(m)] >= T - 1e-6 or m.boosted:     # 自动提速的那步不拉慢（会先到）
                    continue
                k = 2.0 if m.smooth else 1.0
                disc = (m.accel * T) ** 2 - 4 * k * m.accel * d
                m.speed = (m.accel * T - math.sqrt(max(0.0, disc))) / (2 * k)
                m.start(now, refs)

    def sample(self, now, pos):
        out, done = {}, True
        for m in self.moves:
            o, d = m.sample(now, pos)
            out.update(o)
            done = done and d
        return out, done

    def stuck(self, now, limit):
        """参考已经原地等了超过 limit 秒（关节推不动）的关节。"""
        return [m.rid for m in self.moves if m.wait_since is not None and now - m.wait_since > limit]


class Hold:
    def __init__(self, duration, label="保持"):
        self.duration, self.label = duration, label
        self.goals = {}

    def start(self, now, refs):
        self.t0 = now

    def sample(self, now, pos):
        return {}, now - self.t0 >= self.duration


class HandFree:
    """手转：被测关节 P_ref 每帧跟随实测位置、每帧清积分（V_ff 哨兵），不加前馈——固件位置环不出力、速度环只剩
    很小的 P 项阻尼，可以用手转；其余关节照常保持。不能断开 VM 时用它检查编码器（encoder_check.py 分析记录）。"""

    def __init__(self, rid, duration):
        self.rid, self.duration = rid, duration
        self.label = f"手转 {duration:g} s（被测关节放松，其余关节保持）"
        self.goals = {}

    def start(self, now, refs):
        self.t0 = now
        self.next_print = now

    def sample(self, now, pos):
        if now >= self.next_print:
            print(f"    手转：{pos[self.rid]:+6.1f}°，还剩 {self.duration - (now - self.t0):3.0f} s", flush=True)
            self.next_print = now + 2.0
        return {self.rid: (pos[self.rid], 0.0)}, now - self.t0 >= self.duration


class Ask:
    """被测关节停在当前参考，先等 settle 秒停稳，再等用户输入实测角度后回车。"""

    def __init__(self, rid, answers: queue.Queue, settle=1.5):
        self.rid, self.answers, self.settle = rid, answers, settle
        self.label = "等待输入实测角度"
        self.goals = {}
        self.answer = None

    def start(self, now, refs):
        self.t0, self.p, self.asked = now, refs[self.rid], False

    def sample(self, now, pos):
        if not self.asked and now - self.t0 >= self.settle:
            print(f"\n>>> 目标 {self.p:+.1f}°：请量关节实际角度，输入数值后回车（直接回车＝跳过）：", end="", flush=True)
            self.asked = True
        if self.asked and not self.answers.empty():
            self.answer = self.answers.get_nowait()
            if self.answer is None:          # 输入已结束：后面的点也直接跳过
                self.answers.put(None)
            return {}, True
        return {}, False


class Confirm:
    """所有关节保持不动，等用户输入 yes；其他输入＝取消。"""

    def __init__(self, answers: queue.Queue, prompt):
        self.answers, self.prompt = answers, prompt
        self.label = "等待确认"
        self.goals = {}
        self.ok = False

    def start(self, now, refs):
        print(self.prompt, end="", flush=True)

    def sample(self, now, pos):
        if self.answers.empty():
            return {}, False
        answer = self.answers.get_nowait()
        self.ok = answer is not None and answer.strip().lower() == "yes"
        return {}, True


def sweep_plan(args):
    """sweep 的 (速度列表, 各自的加速度)：--accels 和 --speeds 一一对应，不给就都用 --accel。"""
    speeds = [float(x) for x in args.speeds.split(",")]
    accs = [float(x) for x in args.accels.split(",")] if args.accels else [args.accel] * len(speeds)
    if len(accs) != len(speeds) or min(accs) <= 0:
        raise SystemExit(f"--accels 要和 --speeds 一样多个（{len(speeds)} 个），都 > 0")
    return speeds, accs


def build_test_segments(args, rid, answers, home_target=0.0):
    """home_target：测完回到的角度（被测关节回零时 = home_deg，否则 0）；sweep 以 --center（默认它）为中心往返。"""
    targets = [float(x) for x in args.targets.split(",")] if args.targets else []
    c = home_target if args.center is None else args.center
    back = "回到 0" if home_target == 0 else f"回到 {home_target:+g}°"
    if args.test in ("steps", "points") and not targets:
        raise SystemExit(f"{args.test} 需要 --targets，例如 --targets \"2,0,-2,0\"")
    segs = []
    if args.test == "hand":
        return [HandFree(rid, args.seconds)]          # 手转完停在手放下的位置，不自动走回去
    if args.start is not None and args.test in ("steps", "points"):
        segs = [Move(rid, args.start, 10.0, 40.0, f"以 10°/s 移到起点 {args.start:+g}°", smooth=True), Hold(1.0)]
    if args.test == "steps" and args.step_speed:      # 斜坡阶跃：按 --step-speed 平滑走到每个目标再保持（扛重力的关节直接跳会冲）
        for x in targets:
            segs += [Move(rid, x, args.step_speed, args.accel, smooth=True), Hold(args.hold, f"保持 {x:+g}°")]
    elif args.test == "steps":
        segs += [Step(rid, x, args.hold) for x in targets]
    elif args.test == "sweep":
        speeds, accs = sweep_plan(args)
        for sp, ac in zip(speeds, accs):
            for _ in range(args.cycles):
                segs += [Move(rid, c + args.amp, sp, ac, smooth=args.smooth), Hold(args.dwell),
                         Move(rid, c - args.amp, sp, ac, smooth=args.smooth), Hold(args.dwell)]
        # 回去用测试里最慢的速度：这个速度刚试过、能走；固定 20°/s 对肩俯仰太慢，会一顿一冲（10-24 甩起肘中止）
        k = speeds.index(min(speeds))
        segs.append(Move(rid, home_target, speeds[k], accs[k], back, smooth=args.smooth))
    elif args.test == "points":
        for x in targets:
            segs += [Move(rid, x, args.speed, args.accel, smooth=args.smooth), Ask(rid, answers)]
    if args.test in ("steps", "points"):
        segs.append(Move(rid, home_target, 10.0, 40.0, back, smooth=args.smooth))
    if args.return_to_start and args.home.strip().lower() != "none" and segs and isinstance(segs[-1], Move):
        segs.pop()          # 测完直接回上电位置，不先停在零点（第二只手臂肩俯仰水平处有紧段，停下再起步要很大推力）
    return segs


def parse_fric_ff(text):
    """--fric-ff "250" 或 "250,300"（正向、反向大小）→ (正向, 反向)。"""
    vals = [abs(int(float(x))) for x in text.split(",")] if text else [0]
    pos, neg = vals[0], vals[-1]
    if max(pos, neg) > FRIC_FF_MAX:
        raise SystemExit(f"--fric-ff 不能超过 {FRIC_FF_MAX}")
    return pos, neg


def parse_pair(text):
    """"2.6" 或 "0,3"（正向、反向）→ (正向, 反向)，都取非负。"""
    vals = [abs(float(x)) for x in str(text).split(",")] if text else [0.0]
    return vals[0], vals[-1]


def parse_zone(text):
    """"3,35" → (3.0, 35.0)（保留符号，负角度用 --dither-zone="-10,20" 写法）；"" → ()。"""
    if not str(text).strip():
        return ()
    vals = [float(x) for x in str(text).split(",")]
    if len(vals) != 2:
        raise SystemExit(f"区间写成 \"下,上\"：{text}")
    return tuple(vals)


def parse_fric_map(text):
    """"62:0,70:80,74:280|68:0,70:130,80:140"（正向表|反向表，角度:附加PWM）→ ((正向表), (反向表))。"""
    parts = (str(text).split("|") + [""])[:2]
    out = []
    for part in parts:
        pts = []
        for item in (x.strip() for x in part.split(",") if x.strip()):
            a, _, v = item.partition(":")
            pts.append((float(a), float(v)))
        pts.sort()
        out.append(tuple(pts))
    return tuple(out)


def parse_start_near(text, joints):
    """--start-near "shoulder_roll=85,elbow=-30" → {名字: 角度}。"""
    out = {}
    names = {j.name for j in joints}
    for item in (x.strip() for x in (text or "").split(",") if x.strip()):
        name, _, deg = item.partition("=")
        if name.strip() not in names or not deg:
            raise SystemExit(f"--start-near 写法：关节名=角度，例如 shoulder_roll=85（看不懂：{item}）")
        out[name.strip()] = float(deg)
    return out


def parse_pose(text, joints) -> dict:
    """--pose "elbow=45,upper_arm=30" → {名字: 角度}：回零后先把这些关节移到这里、测试时保持，测完移回零点。"""
    out = {}
    names = {j.name for j in joints}
    for item in (x.strip() for x in (text or "").split(",") if x.strip()):
        name, _, deg = item.partition("=")
        if name.strip() not in names or not deg:
            raise SystemExit(f"--pose 写法：关节名=角度，例如 elbow=45（看不懂：{item}）")
        out[name.strip()] = float(deg)
    return out


def parse_spots(text) -> tuple:
    """"79.2:1.3:250:200+89.3:1:300:0"（中心°:半宽°:往正多推:往负多推，几个卡点用 + 连）→ ((79.2, 1.3, 250, 200), …)；"0" → ()。"""
    text = str(text).strip()
    if text in ("0", "none"):
        return ()
    out = []
    for item in (x.strip() for x in text.split("+") if x.strip()):
        f = item.split(":")
        try:
            vals = tuple(float(x) for x in f)
        except ValueError:
            vals = ()
        if len(vals) != 4:
            raise SystemExit(f"spots 写法：中心:半宽:往正多推:往负多推，几个卡点用 + 连，例如 79.2:1.3:250:200+89.3:1:300:0（看不懂：{item}）")
        out.append(vals)
    return tuple(out)


def parse_set(text, joints) -> list:
    """--set "shoulder_pitch.hold_assist=0.8,elbow.kp=20,shoulder_pitch.stiction=300/200" → [(关节名, 字段, 值)]。
    数值字段直接写；开关字段写 0/1；（正向, 反向）两个值的字段用 “/” 隔开（只写一个值就两个方向一样）。"""
    fields = {f: type(v) for f, v in asdict(FFParams()).items()
              if isinstance(v, (int, float)) or (isinstance(v, tuple) and f not in ("fric_map", "dither_zone", "spots"))}
    out = []
    for item in (x.strip() for x in (text or "").split(",") if x.strip()):
        lhs, _, val = item.partition("=")
        name, _, key = lhs.strip().partition(".")
        full = expand_names(name, joints)          # 两只手臂一起跑时不带前缀 = 两只都改
        if full and key == "spots" and val:        # 卡点多推：中心:半宽:往正多推:往负多推，几个卡点用 + 连；写 0 = 清掉
            out += [(n, key, parse_spots(val)) for n in full]
            continue
        if not full or key not in fields or not val:
            raise SystemExit(f"--set 写法：关节名.字段=数值，例如 shoulder_pitch.hold_assist=0.8、shoulder_pitch.stiction=300/200"
                             f"（可改字段：{', '.join(fields)}；看不懂：{item}）")
        if fields[key] is tuple:
            vals = [float(x) for x in val.split("/")]
            value = (vals[0], vals[-1])
        else:
            value = bool(float(val)) if fields[key] is bool else float(val)
        out += [(n, key, value) for n in full]
    return out


@dataclass
class MultiSpec:
    joint: proto.Joint
    center: float
    amp: float           # 符号 = 先往哪边走
    speed: float
    accel: float


def parse_multi(text, joints, default_accel) -> list:
    """--multi "关节:中心:幅度:速度[:加速度],..." → [MultiSpec]。幅度为负＝先往负方向走（让各关节方向错开）。"""
    by_name = {j.name: j for j in joints}
    out = []
    for item in (x.strip() for x in (text or "").split(",") if x.strip()):
        f = [x.strip() for x in item.split(":")]
        if len(f) not in (4, 5) or f[0] not in by_name:
            raise SystemExit(f"--multi 写法：关节:中心:幅度:速度[:加速度]，例如 elbow:35:25:80（看不懂：{item}）")
        try:
            c, a, sp = float(f[1]), float(f[2]), float(f[3])
            acc = float(f[4]) if len(f) == 5 else default_accel
        except ValueError:
            raise SystemExit(f"--multi 里有不是数字的：{item}")
        if a == 0 or not 0 < sp <= 200 or acc <= 0:
            raise SystemExit(f"--multi {item}：幅度不能为 0，速度要在 0~200°/s，加速度要 > 0")
        if any(s.joint.name == f[0] for s in out):
            raise SystemExit(f"--multi 里 {f[0]} 写了两次")
        out.append(MultiSpec(by_name[f[0]], c, a, sp, acc))
    if len(out) < 2:
        raise SystemExit("multi 测试至少要两个关节，例如 --multi \"shoulder_pitch:0:25:60,elbow:35:25:80\"")
    return out


@dataclass
class ShowStep:
    at: float            # 从编排开始算的时刻 s（该关节上一步还没走完就等它走完再开始）
    joint: proto.Joint
    to: float            # 目标角 °（相对机械零点）
    speed: float         # 匀速段速度 °/s（平滑加减速，行程短时到不了这个速度）
    accel: float
    note: str = ""


SHOW_SLOW_WARN = {"shoulder_pitch": 45.0, "elbow": 60.0, "shoulder_roll": 60.0}   # 峰速低于它会明显卡顿（各关节调试结论）


SHOW_TRAJ = None               # 最近一次 load_show 读到的连续轨迹（编排 JSON 的 "traj"）：{"dt": s, "joints": {关节名: [角度…]}}


def load_traj(data, by_name, path):
    """编排 JSON 的 "traj" → {"dt", "series": {关节名: [角度]}}，并生成每个关节的“极值点”假步（只给回零集合、记录用）。"""
    tr = data["traj"]
    dt = float(tr["dt"])
    if not 0.002 <= dt <= 0.05:
        raise SystemExit(f"{path}：traj.dt 要在 0.002～0.05 s")
    series, steps = {}, []
    for name, vals in tr["joints"].items():
        if name not in by_name:
            raise SystemExit(f"{path}：traj 关节名 {name!r} 不对（可选：{', '.join(by_name)}）")
        v = [float(x) for x in vals]
        if len(v) < 2:
            raise SystemExit(f"{path}：traj {name} 至少要 2 个点")
        series[name] = v
        steps.append(ShowStep(0.0, by_name[name], v[-1], 1.0, 1.0, "traj"))
    return {"dt": dt, "series": series}, steps


def load_show(path, joints, default_accel) -> tuple:
    """编排文件（JSON）→ (标题, [ShowStep])。格式见 arm_host/shows/wave.json。
    有 "traj"（连续轨迹：dt + 各关节每个时刻的角度）时按连续轨迹走（TrajLine），返回的步只是每个关节的终点（回零集合、记录用），
    轨迹本身放在 SHOW_TRAJ。"""
    global SHOW_TRAJ
    if not path:
        raise SystemExit("show 测试需要 --script 编排文件，例如 --script ../shows/wave.json")
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    by_name = {j.name: j for j in joints}
    SHOW_TRAJ = None
    if "traj" in data:
        SHOW_TRAJ, steps = load_traj(data, by_name, path)
        return data.get("title", Path(path).stem), steps
    acc = data.get("accel", {})
    steps = []
    for i, st in enumerate(data.get("steps", [])):
        name = st.get("joint")
        if name not in by_name:
            raise SystemExit(f"编排第 {i + 1} 步：关节名 {name!r} 不对（可选：{', '.join(by_name)}）")
        try:
            at, to, sp = float(st["at"]), float(st["to"]), float(st["speed"])
        except (KeyError, ValueError):
            raise SystemExit(f"编排第 {i + 1} 步要有 at（s）、to（°）、speed（°/s）：{st}")
        a = float(st.get("accel", acc.get(name, default_accel)))
        if sp <= 0 or a <= 0:
            raise SystemExit(f"编排第 {i + 1} 步：速度、加速度要 > 0")
        steps.append(ShowStep(at, by_name[name], to, sp, a, st.get("note", "")))
    if not steps:
        raise SystemExit(f"{path} 里没有 steps")
    return data.get("title", Path(path).stem), sorted(steps, key=lambda x: x.at)


RISK_PITCH_DPS = 20.0          # 肩俯仰参考速度超过它算“在动”
RISK_ELBOW_LOW = 25.0          # 肘低于它（靠近 0° 端）时肩俯仰在动：肘易被甩（10-20 wave 收手时 316°/s）
RISK_UA_ELBOW_UP = -35.0       # 大臂低于它时肘往上走：肘的负载反向，前馈把肘推冲出去（10-20 三次中止都是大臂 −46～−60°、肘往上）
RISK_TWIST = 30.0              # 肩滚转、大臂同向都超过它时肘在动：肘的负载反向，前馈会把肘推冲出去（10-20 16:06 两次、16:17 一次中止）
RISK_ROLL_WIDE = 40.0          # |肩滚转| 超过它时肩俯仰在动：肩俯仰冲出会把肘甩起来（10-20 random_big_1 两次 330～343°/s 中止）


def show_risks(steps, home, dt=0.01) -> list:
    """按实机同样的规则采样编排的参考轨迹，找“肩俯仰在动、同时肘在下端或肩滚转转得很开”的时间段。
    home：{关节名: 起始角}。返回 [(开始 s, 结束 s, 说明)]。"""
    names = {st.joint.name: st.joint for st in steps}
    if "shoulder_pitch" not in names and "elbow" not in names:
        return []
    tl = Timeline(steps, "risk")
    refs = {j.reply_id: home.get(n, 0.0) for n, j in names.items()}
    T = max(t1 for _, t1, _, _ in plan_show(steps, home)) + 0.2
    tl.start(0.0, refs)
    pr, er, rr, ur = (names[n].reply_id if n in names else None for n in ("shoulder_pitch", "elbow", "shoulder_roll", "upper_arm"))
    out, cur, t = [], None, 0.0
    while t <= T:
        o, _ = tl.sample(t, refs)
        pv = abs(o.get(pr, (0.0, 0.0))[1]) if pr is not None else 0.0
        why = []
        ev = o.get(er, (0.0, 0.0))[1] if er is not None else 0.0
        if abs(ev) > RISK_PITCH_DPS:              # 没用到的关节停在零点（按 0° 算）
            a1 = o.get(rr, (refs[rr], 0.0))[0] if rr is not None else 0.0
            a2 = o.get(ur, (refs[ur], 0.0))[0] if ur is not None else 0.0
            if a1 * a2 > 0 and min(abs(a1), abs(a2)) > RISK_TWIST:
                why.append(f"肘在动、肩滚转和大臂同向都超过 {RISK_TWIST:g}°")
            elif ev > 0 and a2 < RISK_UA_ELBOW_UP:
                why.append(f"肘往上走、大臂低于 {RISK_UA_ELBOW_UP:g}°")
        if pv > RISK_PITCH_DPS:
            if er is not None and o.get(er, (refs[er], 0.0))[0] < RISK_ELBOW_LOW:
                why.append(f"肘 < {RISK_ELBOW_LOW:g}°")
            if rr is not None and abs(o.get(rr, (refs[rr], 0.0))[0]) > RISK_ROLL_WIDE:
                why.append(f"|肩滚转| > {RISK_ROLL_WIDE:g}°")
        key = "、".join(why)
        if key and cur and cur[2] == key and t - cur[1] < 2 * dt:
            cur[1] = t
        elif key:
            if cur:
                out.append(tuple(cur))
            cur = [t, t, key]
        t += dt
    if cur:
        out.append(tuple(cur))
    return [(a, b, (f"{k}：这个姿态下肘的负载反向，前馈会把肘推冲出去" if k.startswith("肘") else
                     f"肩俯仰在动时{k}，肩俯仰冲出会把肘甩起来")) for a, b, k in out]


def soft_stop_ref(rt, cap, p, v, m, now, on_freeze=None):
    """终点软停止：参考刚到终点（这一帧参考速度为 0、上一帧不为 0）后，关节如果冲过目标，参考就跟着它（最多冲过 cap°），
    关节停下（或到时间）就把参考定在那里——固件看不到误差，不往回拉；没冲过（还没到）时照常用目标。
    p/v：这一帧段给的参考和参考速度；m：实测位置（测试坐标）。返回实际要发的参考。"""
    prev_v, rt.ss_prev_v = rt.ss_prev_v, v
    if v != 0:
        rt.ss = None
        return p
    if prev_v != 0:                                   # 参考刚到终点
        rt.ss = {"target": p, "dir": 1.0 if prev_v > 0 else -1.0, "t0": now, "ref": p,
                 "still": None, "frozen": False}
    s = rt.ss
    if s is None:
        return p
    if abs(p - s["target"]) > 1e-6 and abs(p - s["ref"]) > 1e-6:   # 段给了别的参考：新的一步开始了
        rt.ss = None
        return p
    if s["frozen"]:
        return s["ref"]
    over = (m - s["target"]) * s["dir"]
    s["ref"] = s["target"] + s["dir"] * min(max(over, 0.0), cap)
    vm = rt.speed_dps(0.06)
    if vm is not None and abs(vm) < SOFT_STOP_STILL_DPS:
        s["still"] = s["still"] or now
    else:
        s["still"] = None
    if (s["still"] is not None and now - s["still"] >= SOFT_STOP_STILL_SEC) or now - s["t0"] > SOFT_STOP_MAX_SEC:
        s["frozen"] = True
        if on_freeze is not None:
            on_freeze(rt, s, over, now)
    return s["ref"]


def plan_show(steps, home) -> list:
    """离线按“到时间且该关节空闲才开始”排出每步的 (开始, 结束, 起点, 峰速)；home：{关节名: 起始角}。"""
    free, cur, out = {}, dict(home), []
    for st in steps:
        n = st.joint.name
        t0 = max(st.at, free.get(n, 0.0))
        m = Move(st.joint.reply_id, st.to, st.speed, st.accel, smooth=True)
        m.start(0.0, {st.joint.reply_id: cur.get(n, 0.0)})
        T = 2 * m.ta + m.tf
        out.append((t0, t0 + T, cur.get(n, 0.0), m.vp))
        free[n], cur[n] = t0 + T, st.to
    return out


class Timeline:
    """按编排让各关节各走各的：每个关节一个队列，到了开始时刻且上一步走完就开始下一步（平滑加减速 Move），
    没在走的关节停在上一个目标。started_now：这一帧刚开始走的关节（给“每段清积分”用）。"""

    def __init__(self, steps, label):
        self.steps, self.label = steps, label
        self.goals = {}
        for st in steps:
            self.goals[st.joint.reply_id] = st.to
        self.log = []                      # (开始时刻 perf_counter, ShowStep)

    def start(self, now, refs):
        self.t0 = now
        self.cur = dict(refs)
        self.queue = {}
        for st in self.steps:
            self.queue.setdefault(st.joint.reply_id, collections.deque()).append(st)
        self.active = {r: None for r in self.queue}
        self.started_now = set()

    def sample(self, now, pos):
        t = now - self.t0
        out, self.started_now = {}, set()
        for r, q in self.queue.items():
            m = self.active[r]
            if m is None and q and t >= q[0].at:
                st = q.popleft()
                m = Move(r, st.to, st.speed, st.accel, smooth=True)
                m.start(now, self.cur)
                self.active[r] = m
                self.started_now.add(r)
                self.log.append((now, st))
            if m is not None:
                o, d = m.sample(now, pos)
                out.update(o)
                self.cur[r] = o[r][0]
                if d:
                    self.active[r] = None
            else:
                out[r] = (self.cur[r], 0.0)
        done = all(not q for q in self.queue.values()) and all(m is None for m in self.active.values())
        return out, done


class TrajLine:
    """连续轨迹编排：各关节按 traj（每 dt 秒一个角度）线性插值给参考位置，参考速度用相邻两点的差，中间不停。
    第一个点要等于回零位置（csv_to_show.py --traj 生成时从回零位置平滑接过去）。"""

    def __init__(self, traj, by_name, label):
        self.dt, self.label = traj["dt"], label
        self.series = {by_name[n].reply_id: v for n, v in traj["series"].items()}
        self.names = {by_name[n].reply_id: n for n in traj["series"]}
        self.goals = {r: v[-1] for r, v in self.series.items()}
        self.n = max(len(v) for v in self.series.values())
        self.log = []
        self.started_now = set()

    def duration(self):
        return (self.n - 1) * self.dt

    def start(self, now, refs):
        self.t0 = now
        self.cur = dict(refs)
        self.offset = {r: refs[r] - v[0] for r, v in self.series.items()}   # 起点和当前参考差一点：0.5 s 里渐渐补掉
        self.started_now = set(self.series)

    def sample(self, now, pos):
        t = now - self.t0
        x = t / self.dt
        out = {}
        w = max(0.0, 1.0 - t / 0.5)
        for r, v in self.series.items():
            k = int(x)
            if k >= len(v) - 1:
                p, vel = v[-1], 0.0
            else:
                f = x - k
                p = v[k] + (v[k + 1] - v[k]) * f
                vel = (v[k + 1] - v[k]) / self.dt
            p += self.offset[r] * w
            out[r] = (p, vel)
            self.cur[r] = p
        if t > 0:
            self.started_now = set()
        return out, x >= self.n - 1


def build_multi_segments(args, specs) -> list:
    """各关节同时在 中心±幅度 之间往返（每段一起出发；默认同步——最慢的关节定时间、其余降速同时到达；
    --no-sync 时各按自己的速度、先到的等着），全部到位再一起停 --dwell 秒，最后一起回到回零目标。"""
    def to_end(sgn, lab, sync):
        return [Together([Move(s.joint.reply_id, s.center + sgn * s.amp, s.speed, s.accel, smooth=args.smooth)
                          for s in specs], lab, sync=sync), Hold(args.dwell)]
    # 起步段从回零位置出发，各关节走的距离和往返时不同（肘从 +10° 端出发），同步会把别的关节拖得很慢 → 起步不同步
    segs = to_end(1, "同时移到第一端（起步）", False)
    for _ in range(args.cycles):
        segs += to_end(-1, "同时移到第二端", not args.no_sync) + to_end(1, "同时移到第一端", not args.no_sync)
    # 回零：各按自己的测试速度、不同步（同步会把肩俯仰拖到 ~10°/s，一级一级往下走）
    segs.append(Together([Move(s.joint.reply_id, home_deg(s.joint), s.speed, s.accel, smooth=args.smooth)
                          for s in specs], "同时回到零点"))
    return segs


# ---------------------------------------------------------------- 不接硬件时的假手臂

class FakeArm:
    """每个关节按一阶惯性（80 ms）跟随 P_ref；用于自测本工具的流程和安全检查。"""

    def __init__(self, joints, stick_deg=0.0):
        self.joints = joints
        self.stick, self.slip = stick_deg, {}    # --fake-stick：离目标不到这么多度就不动，超过后一路追到 0.3 倍以内再停（自测卡住救援的逻辑）
        self.in_traj = False                     # 只在连续轨迹段里粘（主循环告诉它）；回零时照常跟
        self.t0 = time.perf_counter()
        self.angle = {}
        for i, j in enumerate(joints):
            zero = j.zero_raw if j.zero_raw is not None else 3000 * (i + 1)
            off = FAKE_START_OFFSETS[i % len(FAKE_START_OFFSETS)]
            if j.direction == -1:                # 假手臂模拟的是总线上的原始编码器；上电偏移按关节坐标给
                zero, off = (-zero) % 32768, -off
            self.angle[j.reply_id] = float(zero + off)
        self.origin = dict(self.angle)
        self.last = time.perf_counter()
        self.pending = []
        self.lock = threading.Lock()

    def timing_text(self):
        return "假手臂（--fake）"

    def status_text(self):
        return "假总线"

    def transmit(self, msg_ptr, count, timeout_ms=100):
        msg = msg_ptr._obj
        vals = proto.struct.unpack("<32h", bytes(msg.Data[:64]))
        now = time.perf_counter()
        dt = now - self.last
        self.last = now
        with self.lock:
            frames = {}                          # 回包 ID → 16 字节（共用一块板的两个关节各占 8 字节）
            for j in self.joints:
                target = self.origin[j.reply_id] + vals[j.slot]
                old = self.angle[j.reply_id]
                if self.stick > 0 and self.in_traj:
                    gap = abs(target - old) * j.deg_per_count
                    if self.slip.get(j.reply_id):
                        self.slip[j.reply_id] = gap >= 0.3 * self.stick
                    else:
                        self.slip[j.reply_id] = gap > self.stick
                    if not self.slip[j.reply_id]:
                        target = old
                self.angle[j.reply_id] = old + (target - old) * min(1.0, dt / 0.08)
                spd = (self.angle[j.reply_id] - old) / max(dt, 1e-4) / 64
                raw = int(round(self.angle[j.reply_id])) % 32768
                data = proto.struct.pack("<4h", raw, int(max(-32768, min(32767, spd))), 0, 0)
                buf = frames.setdefault(j.rx_id, bytearray(16))
                buf[j.fb_offset:j.fb_offset + 8] = data
            for rid, buf in frames.items():
                self.pending.append((now + 0.0008, rid, bytes(buf)))
        return count

    def receive(self, buf, max_items, timeout_ms):
        deadline = time.perf_counter() + timeout_ms / 1000
        while True:
            now = time.perf_counter()
            with self.lock:
                ready = [p for p in self.pending if p[0] <= now][:max_items]
                self.pending = [p for p in self.pending if p not in ready]
            if ready or now >= deadline:
                break
            time.sleep(0.0005)
        for i, (_, rid, data) in enumerate(ready):
            buf[i].ID, buf[i].FrameType, buf[i].DLC, buf[i].TimeStamp = rid, 0x0C, 10, int((now - self.t0) * 1e6)
            ctypes.memmove(buf[i].Data, data, len(data))
        return len(ready)

    def status(self):
        return None

    def close(self):
        pass


# ---------------------------------------------------------------- 运行

class JointRt:
    def __init__(self, joint: proto.Joint):
        self.joint = joint
        self.unwrap = None
        self.fb = None
        self.last_t = None
        self.p_ref = 0           # count，相对会话零点（MCU 本次上电后收到第一帧 0x301 时的位置）
        self.v_ff = 0            # raw
        self.pwm_ff = 0
        self.stall_since = None
        self.push_since, self.push_pos = None, 0.0   # 输出 PWM 很大时开始计时的时刻和当时的位置（见 push_stuck）
        self.origin_deg = None   # 会话零点离机械零点多少度（没标零点为 None；单圈编码器按最短方向判断）
        self.base_deg = 0.0      # 会话零点在测试坐标里的位置：回零的关节 = origin_deg，其余 = 0
        self.hist = collections.deque(maxlen=32)   # (分析盒硬件时间戳 µs, pos count)，给主动阻尼算速度
        self.stick_on, self.stuck_since, self.stick_lock_until = False, None, 0.0   # 起步/停住补偿状态
        self.stick_t0 = 0.0      # 起步力开始加的时刻（渐增用）
        self.guard = None        # (下, 上) 离机械零点的允许角度；上电就在限位保护带里时放宽到上电位置外 1°
        self.reset_pending = False
        self.carry, self.carry_t, self.carry_lock = 0.0, 0.0, 0.0   # i_carry：转进前馈的积分、转入时刻、这之前不再转（回包还没反映清零）
        self.osc_sign, self.osc_rev = 0, collections.deque()
        self.dither_sign = 1     # 区内抖动的当前符号（每帧换号）
        self.v_log = None        # 这一帧 V_ff 发的是清积分哨兵（i_free）时，记录里写本来的 V_ff
        self.ss = None           # 终点软停止的状态（见 soft_stop_ref）
        self.traj = False        # 这一帧在连续轨迹段里（卡住救援：参考慢也按落后方向推、卡住时不清积分）
        self.traj_t = 0.0        # 连续轨迹开始后过了多少秒（traj_progress_span 用）
        self.prog_hist = collections.deque(maxlen=96)   # (时刻, 实测角°, 预期位置°)：进度判据最多往回看 0.30 s
        self.prog_xm, self.prog_t = None, None          # 进度判据的预期位置（参考过一阶惯性）、上一帧时刻
        self.prog_since, self.prog_on, self.prog_lock, self.prog_dir = None, False, 0.0, 0
        self.stick_p0, self.stick_lag_peak, self.stick_dir = 0.0, 0.0, 0   # 起步力加上时的位置、加力期间的最大落后、方向
        self.dbg_stick_pwm, self.dbg_carry = 0.0, 0.0   # 这一帧实际追加的起步力、积分转进前馈的量（写进记录）
        self.dbg_events = []                            # 救援状态变化（主循环取走写进 events）
        self.ss_prev_v = 0.0     # 上一帧的参考速度（判断“刚到终点”）
        self.last_move_t = -1e9  # 参考最后一次在动的时刻（主动阻尼只在动时和刚停下时加）
        self.last_dir = 0        # 参考最后一次在动的方向（刚停下时摩擦项按它推到位）
        self.arrived = False     # 这一段参考停下后关节是否已到位（到位后不再推）   # 振荡检测：上次高速时的方向、最近的高速换向时刻

    def carry_now(self, now: float, decay: float, v: float | None = None) -> float:
        """i_carry：转进前馈的积分现在还剩多少（线性减到 0）。给了参考速度 v 时只在积分顺着运动方向时给：
        逆着的积分（停住时往回拉、下一步往前走）清掉就是了，转进来会把起步压住 0.15 s，参考跑远后再一冲一卡（2026-11-02 肘 70°）。"""
        if decay <= 0 or not self.carry or (v is not None and self.carry * v <= 0):
            return 0.0
        return self.carry * max(0.0, 1.0 - (now - self.carry_t) / decay)

    def take_integral(self, now: float, decay: float) -> None:
        """这一帧要清固件积分：i_carry 时把回包里的积分（清之前的值）加进前馈的渐减项。"""
        if decay <= 0 or self.fb is None or now < self.carry_lock or abs(self.fb.pi_integral) < I_CARRY_MIN:
            return
        self.carry = self.carry_now(now, decay) + self.fb.pi_integral
        self.carry_t, self.carry_lock = now, now + I_CARRY_LOCK

    def speed_dps(self, window: float):
        """最近 window 秒编码器位置的最小二乘斜率（关节°/s），用分析盒逐帧硬件时间戳；数据不够时 None。
        比两端差分抗噪（肩俯仰编码器噪声大：静止时 10 ms 差分抖 ±20°/s）。"""
        if len(self.hist) < 2:
            return None
        t1 = self.hist[-1][0]
        ts, ps = [], []
        for t0, p0 in reversed(self.hist):
            dt = ((t1 - t0) % (1 << 32)) / 1e6
            ts.append(-dt)
            ps.append(p0)
            if dt >= window:
                break
        else:
            return None
        n = len(ts)
        mt, mp = sum(ts) / n, sum(ps) / n
        den = sum((t - mt) ** 2 for t in ts)
        return sum((t - mt) * (q - mp) for t, q in zip(ts, ps)) / den / self.cpd if den > 0 else None

    def spread_deg(self, window: float):
        """最近 window 秒编码器位置的峰峰值（关节°）；数据不够时 None。"""
        if len(self.hist) < 2:
            return None
        t1 = self.hist[-1][0]
        lo = hi = self.hist[-1][1]
        for t0, p0 in reversed(self.hist):
            lo, hi = min(lo, p0), max(hi, p0)
            if ((t1 - t0) % (1 << 32)) / 1e6 >= window:
                return (hi - lo) / self.cpd
        return None

    @property
    def cpd(self) -> float:        # count / 关节度
        return 1.0 / self.joint.deg_per_count

    @property
    def pos(self):                 # count，相对会话零点
        return None if self.unwrap is None else self.unwrap.position

    def pos_deg(self) -> float:    # 测试坐标里的实际位置
        return self.pos / self.cpd + self.base_deg

    def push_stuck(self, now: float, pwm: int) -> bool:
        """输出 PWM 超过 PUSH_STUCK_PWM、持续 PUSH_STUCK_SEC 却走不到 PUSH_STUCK_MOVE_DEG 时返回 True。"""
        if abs(pwm) < PUSH_STUCK_PWM:
            self.push_since = None
            return False
        pos = self.pos_deg()
        if self.push_since is None or abs(pos - self.push_pos) > PUSH_STUCK_MOVE_DEG:
            self.push_since, self.push_pos = now, pos
        return now - self.push_since > PUSH_STUCK_SEC

    def abs_deg(self):             # 离机械零点的实际位置
        return None if self.origin_deg is None else self.pos / self.cpd + self.origin_deg


def out_dir(args, arm=None) -> Path:
    """记录和状态文件的目录；第二、三只手臂放 logs/arm2、logs/arm3（两只一起跑的记录放 logs/arm23）；
    假手臂单独放 …/fake，不碰真机的 session_state.json。"""
    arm = arm or args.arm
    base = LOG_DIR / f"arm{arm}" if arm != "1" else LOG_DIR
    return base / "fake" if args.fake else base


BUS_ARMS = ("2", "4")          # 装在同一个身体、同一路 CAN 上的手臂：每帧 0x301 两只都收（没在测的那只槽位里是 0）；第四只接替第三只


def state_paths(args, driven_only=False) -> list:
    """会话状态文件（固件里的 P_ref 是每只手臂自己的）。driven_only：本次在动的手臂（两只一起跑 = 两只）；
    否则再加上同一路 CAN 上的另一只——本工具发的 0 也会把它拉回它上次的上电位置。"""
    arms = DUAL_ARMS.get(args.arm, (args.arm,))
    if not driven_only and (args.arm in BUS_ARMS or args.arm in DUAL_ARMS):
        arms = BUS_ARMS
    return [out_dir(args, a) / STATE_NAME for a in arms]


def others_by_arm(rts) -> dict:
    """{手臂: {关节名（不带前缀）: 离机械零点的实测角}}：重力耦合、整臂姿态只看同一只手臂的关节。"""
    out = collections.defaultdict(dict)
    for rt in rts.values():
        out[rt.joint.arm][rt.joint.base_name] = rt.abs_deg()
    return out


def expand_names(name, joints) -> list:
    """关节名 → 全名列表：写全名就是它；两只手臂一起跑时写不带前缀的名字 = 两只手臂的这个关节。"""
    return [j.name for j in joints if j.name == name or (j.arm and j.base_name == name)]


def parse_return_joint(text, joints) -> dict:
    """--return-joint "a2_forearm=10/20" → {全名: (速度, 加速度)}：个别关节回上电位置用自己的速度、加速度。"""
    out = {}
    for item in (x.strip() for x in (text or "").split(",") if x.strip()):
        nm, _, val = item.partition("=")
        speed, _, accel = val.partition("/")
        try:
            pair = (float(speed), float(accel))
        except ValueError:
            raise SystemExit(f"--return-joint 写法：关节名=速度/加速度，例如 a2_forearm=10/20（看不懂：{item}）")
        names = expand_names(nm.strip(), joints)
        if not names or min(pair) <= 0:
            raise SystemExit(f"--return-joint {item}：没有这个回零的关节，或速度、加速度不大于 0")
        out.update((n, pair) for n in names)
    return out


def save_state(path: Path, clean: bool, note: str, extra=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"clean": clean, "note": note, "time": datetime.now().isoformat(timespec="seconds")}
    if extra:
        data.update(extra)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")


def home_set(args, joints, test_joint) -> list:
    """按 --home 选出要回零的关节；被测关节总在里面（--home none 除外）。"""
    spec = args.home.strip()
    if spec.lower() == "none":
        if args.test == "home":
            raise SystemExit("home 测试不能和 --home none 一起用。")
        return []
    names = {test_joint.name}
    if spec.lower() == "all":
        names |= {j.name for j in joints if j.zero_raw is not None and j.base_name not in NO_AUTO_HOME}
    elif spec.lower() != "test":
        listed = {x.strip() for x in spec.split(",") if x.strip()} - {"test"}
        unknown = listed - {j.name for j in joints}
        if unknown:
            raise SystemExit(f"--home 里有未知关节：{', '.join(sorted(unknown))}（可选：{', '.join(j.name for j in joints)}）")
        names |= listed
    homed = [j for j in joints if j.name in names]
    missing = [j.label for j in homed if j.zero_raw is None]
    if missing:
        raise SystemExit(f"{'、'.join(missing)} 在 joints.csv 里没有 zero_raw，不能回零。先标定零点，或加 --home none。")
    return homed


def preflight(args, test: JointRt, homed, segs, ffp, specs=(), show_steps=(), show_title="") -> None:
    """ffp：{reply_id: FFParams}，加上位机补偿的关节（被测关节 + 回零的关节）。specs：multi 测试的各关节。"""
    j = test.joint
    rid = j.reply_id
    lines = [f"被测关节：{j.label} {id_text(j)}（减速比 {j.gear:g}，1° = {test.cpd:.1f} count）。"]
    if show_steps and SHOW_TRAJ:
        tr = SHOW_TRAJ
        dt = tr["dt"]
        lines = [f"连续轨迹编排：{show_title}（{len(tr['series'])} 个关节，每 {dt * 1000:g} ms 一个点，"
                 f"共 {(max(len(v) for v in tr['series'].values()) - 1) * dt:.1f} s）"]
        by_n = {st.joint.name: st.joint for st in show_steps}
        home = {h.name: home_deg(h) for h in homed}
        for n, v in tr["series"].items():
            jj = by_n[n]
            lo_v, hi_v = min(v), max(v)
            if jj.min_deg is not None and jj.max_deg is not None and not (
                    jj.min_deg + LIMIT_MARGIN_DEG - 0.05 <= lo_v and hi_v <= jj.max_deg - LIMIT_MARGIN_DEG + 0.05):
                raise SystemExit(f"连续轨迹：{jj.label} {lo_v:+.1f}～{hi_v:+.1f}° 超出允许范围 "
                                 f"{jj.min_deg + LIMIT_MARGIN_DEG:+g}..{jj.max_deg - LIMIT_MARGIN_DEG:+g}°")
            if max(abs(lo_v), abs(hi_v)) > args.max_deg:
                raise SystemExit(f"连续轨迹：{jj.label} 到 {max(abs(lo_v), abs(hi_v)):.1f}°，超过 --max-deg {args.max_deg:g}°")
            vmax = max(abs(b - a) for a, b in zip(v, v[1:])) / dt
            amax = max((abs(c - 2 * b + a) for a, b, c in zip(v, v[1:], v[2:])), default=0.0) / dt / dt
            if vmax > 0.8 * args.max_speed:
                raise SystemExit(f"连续轨迹：{jj.label} 最快 {vmax:.0f}°/s，太接近 --max-speed {args.max_speed:g}")
            if abs(v[0] - home.get(n, v[0])) > 1.0:
                raise SystemExit(f"连续轨迹：{jj.label} 第一个点 {v[0]:+.1f}° 不是回零位置 {home.get(n, 0.0):+.1f}°")
            lines.append(f"  {jj.label:4s} {lo_v:+6.1f}～{hi_v:+6.1f}°  最快 {vmax:5.0f}°/s  最大加速度 {amax:6.0f}°/s²")
        lines.append(f"  结束后停 {args.dwell:g} s 再以 30°/s 回零。")
    elif show_steps:
        lines = [f"编排：{show_title}（{len(show_steps)} 步）"]
        home = {h.name: home_deg(h) for h in homed}
        plan = plan_show(show_steps, home)
        warns = []
        for st, (t0, t1, p0, vp) in zip(show_steps, plan):
            jj = st.joint
            if jj.min_deg is not None and jj.max_deg is not None and not (
                    jj.min_deg + LIMIT_MARGIN_DEG <= st.to <= jj.max_deg - LIMIT_MARGIN_DEG):
                raise SystemExit(f"编排：{jj.label}目标 {st.to:+g}° 超出允许范围 "
                                 f"{jj.min_deg + LIMIT_MARGIN_DEG:+g}..{jj.max_deg - LIMIT_MARGIN_DEG:+g}°")
            if abs(st.to) > args.max_deg:
                raise SystemExit(f"编排：{jj.label}目标 {st.to:+g}° 超过 --max-deg {args.max_deg:g}°")
            if vp > 0.8 * args.max_speed:
                raise SystemExit(f"编排：{jj.label} {t0:.2f}s 那步峰速 {vp:.0f}°/s 太接近 --max-speed {args.max_speed:g}")
            late = f"（晚 {t0 - st.at:.2f}s：等上一步）" if t0 > st.at + 1e-6 else ""
            lines.append(f"  {t0:6.2f}～{t1:6.2f}s  {jj.label:4s} {p0:+6.1f} → {st.to:+6.1f}°  峰速 {vp:5.1f}°/s{late}"
                         + (f"  {st.note}" if st.note else ""))
            if abs(st.to - p0) > 3 and vp < SHOW_SLOW_WARN.get(jj.base_name, 0):
                warns.append(f"{jj.label} {t0:.2f}s 那步峰速 {vp:.0f}°/s，低于 {SHOW_SLOW_WARN[jj.base_name]:g}，可能卡顿")
        lines.append(f"  编排共约 {max(t1 for _, t1, _, _ in plan):.1f} s，结束后停 {args.dwell:g} s 再以 30°/s 回零。")
        if args.arm == "1":               # 这些姿态规则是第一只手臂的（肩俯仰磨损段、肘负载反向），第二、三只手臂不适用
            warns += [f"{a:.2f}～{b:.2f}s {k}" for a, b, k in show_risks(show_steps, home)]
        lines += [f"  注意：{w}" for w in warns]
    if specs:
        lines = ["多关节同时运动："]
        for s in specs:
            jj, r = s.joint, s.joint.reply_id
            tg = [x.goals[r] for x in segs if r in x.goals]
            lines.append(f"  {jj.label}：{s.center:+g}° ± {abs(s.amp):g}°（先往{'正' if s.amp > 0 else '负'}），"
                         f"{s.speed:g}°/s，加速度 {s.accel:g}°/s²")
            if max(abs(x) for x in tg) > args.max_deg:
                raise SystemExit(f"{jj.label}目标最大 {max(abs(x) for x in tg):g}° 超过 --max-deg {args.max_deg:g}°。")
            if jj.min_deg is not None and jj.max_deg is not None:
                lo, hi = jj.min_deg + LIMIT_MARGIN_DEG, jj.max_deg - LIMIT_MARGIN_DEG
                bad = [x for x in tg if not lo <= x <= hi]
                if bad:
                    raise SystemExit(f"{jj.label}目标 {bad[0]:+g}° 超出允许范围 {lo:+g}..{hi:+g}°"
                                     f"（joints.csv 的限位各留 {LIMIT_MARGIN_DEG:g}°）。")
        lines.append(f"  每段各关节一起出发、" + ("同时到达（最慢的定时间，其余按比例降速）" if not args.no_sync else "各按自己的速度、先到的等着")
                     + f"，到位后一起停 {args.dwell:g} s，共 {args.cycles} 个来回；"
                     "所有参与的关节都按“被测关节”检查跟踪误差、速度、振荡。")
    if homed:
        lines.append(f"回零：{'、'.join(h.label + (f'（到 {home_deg(h):+g}°）' if home_deg(h) else '') for h in homed)} "
                     f"先以 {args.home_speed:g}°/s 移到机械零点，"
                     "测试角度相对机械零点；" + (f"测完以 {args.return_speed or args.home_speed:g}°/s 回到上电位置。" if args.return_to_start
                                      else "测完停在零点。")
                     + "其余关节保持在上电位置。")
        for h in homed:
            if h.gear > 1:
                lines.append(f"  {h.label}是 {h.gear:g}:1、单圈编码器：上电时必须离零点 "
                             f"{min(args.home_max_deg, h.unique_half_range_deg):g}° 以内，回零前会打印判断出的角度让你核对。")
            if h.base_name in NO_AUTO_HOME:
                lines.append(f"  !!! {h.label}增益没调好、扛重力弱：回零时可能振荡或推不动（推不动 {HOME_STUCK_SEC:g} s 自动中止）。"
                             "回零中别用手推（会触发速度保护）。")
    else:
        lines.append("不回零：测试角度相对本次上电时的姿态；其余关节保持在上电位置。")
    targets = [s.goals[rid] for s in segs if rid in s.goals]
    worst = max((abs(x) for x in targets), default=0.0)
    if worst > args.max_deg:
        raise SystemExit(f"目标最大 {worst:g}° 超过 --max-deg {args.max_deg:g}°。确认关节在这个范围内安全后再加大 --max-deg。")
    if homed and j.min_deg is not None and j.max_deg is not None:
        lo, hi = j.min_deg + LIMIT_MARGIN_DEG, j.max_deg - LIMIT_MARGIN_DEG
        bad = [x for x in targets if not lo <= x <= hi]
        if bad:
            raise SystemExit(f"目标 {bad[0]:+g}° 超出{j.label}允许范围 {lo:+g}..{hi:+g}°"
                             f"（joints.csv 的限位各留 {LIMIT_MARGIN_DEG:g}°）。")
    reach = proto.INT16_MAX / test.cpd             # P_ref 是 int16：最多离上电位置这么远
    if homed and reach - worst < args.home_max_deg:
        lines.append(f"  目标最大 {worst:g}°：P_ref 只能离上电位置 ±{reach:.0f}°，所以上电时{j.label}必须离零点 "
                     f"{reach - worst:.0f}° 以内。")
    if args.pose:
        lines.append(f"其余关节姿态：{args.pose}（回零后移过去：肩俯仰、肘、肩滚转至少 60°/s，其余 {args.pose_speed:g}°/s；"
                     "肩俯仰最后动；测试中保持，测完肩俯仰先回零）。")
    for r, prm in ffp.items():
        jj = next(h for h in [j] + list(homed) if h.reply_id == r)
        check_ff(prm, jj)
        src = "命令行 + host_ff.json" if r == rid else "host_ff.json"
        lines.append(f"上位机补偿 {jj.label}（{src}）：" + ("、".join(describe_ff(prm)) or "无")
                     + "。回零开始后 0.5 s 渐增；中止时保留重力/回中项。")
    # 阶跃起步时下位机速度设定 = KP*误差>>15（限 1200 raw）；太大会冲过 --max-speed 被中止
    if args.test == "steps" and args.step_speed:
        lines.append(f"斜坡阶跃：以 {args.step_speed:g}°/s 平滑走到每个目标，再保持 {args.hold:g} s。")
    elif args.test == "steps":
        prev, biggest = (args.start or 0.0), 0.0
        for s in segs:
            if isinstance(s, Step):
                biggest = max(biggest, abs(s.target - prev))
                prev = s.target
        set_pt = min(biggest * test.cpd * j.fw_pos_kp / 32768, 1200)
        set_dps = set_pt * proto.SPEED_RAW_COUNTS_PER_S / test.cpd
        lines.append(f"最大阶跃 {biggest:g}°：起步速度设定约 {set_pt:.0f} raw（{set_dps:.0f}°/s）。")
        if set_dps > 0.8 * args.max_speed:
            raise SystemExit(f"阶跃太大：起步速度设定约 {set_dps:.0f}°/s，会冲过 --max-speed {args.max_speed:g}°/s。"
                             "请减小阶跃，或改用 sweep / points 平滑移动。")
    elif args.test == "sweep":
        # 峰速 = min(设定, √(行程·加速度))（--smooth 时 √(行程·加速度/2)）：行程短、加速度小时到不了设定速度
        stroke, k = 2 * abs(args.amp), (2.0 if args.smooth else 1.0)
        peaks = []
        for sp, ac in zip(*sweep_plan(args)):
            m = Move(0, stroke, sp, ac, smooth=args.smooth)
            m.start(0.0, {0: 0.0})
            peaks.append((sp, m.vp))
        acc_text = f"加速度 {args.accels}" if args.accels else f"加速度 {args.accel:g}°/s²"
        lines.append(f"往返行程 {stroke:g}°、{acc_text}{'（平滑）' if args.smooth else ''}：实际峰速 "
                     + "、".join(f"{sp:g}→{vp:.0f}" for sp, vp in peaks) + " °/s。")
        for sp, vp in peaks:
            if vp < sp - 0.5:
                lines.append(f"  !!! {sp:g}°/s 到不了（只到 {vp:.0f}）：要到 {sp:g}°/s，--accel 至少 {k * sp * sp / stroke:.0f}。")
        top = max(vp for _, vp in peaks)
        if top > 0.8 * args.max_speed:
            raise SystemExit(f"sweep：峰速 {top:.0f}°/s 太接近 --max-speed {args.max_speed:g}（速度超过它就中止），"
                             f"先把 --max-speed 加到 {top / 0.8:.0f} 以上。")
    lines += [("只回零，停在零点。" if args.test == "home" else
               (f"测试：{args.test}，共 {len(segs)} 段；" if (specs or show_steps) else f"测试：{args.test}，共 {len(segs)} 段，最大 {worst:g}°；")) + f"命令 {args.rate:g} Hz，记录全部回包。",
              f"中止条件：被测关节跟踪误差 > {args.track_max_deg:g}°"
              + (f"（{args.track_max_joint} 单独设）" if args.track_max_joint else "") + f"、速度 > {args.max_speed:g}°/s、"
              f"离限位 < {LIMIT_GUARD_DEG:g}°"
              + (f"、{OSC_WINDOW:g} s 内以 >{OSC_MIN_DPS:g}°/s 来回换向 {args.osc_max} 次（振荡）" if args.osc_max else "")
              + f"；任一关节积分顶到限幅 {STALL_FRACTION:.0%} 且偏离 > {STALL_ERR_DEG:g}° "
              f"持续 {args.stall_sec:g} s（堵转，{j.label}限幅 {j.i_limit}）、"
              f"PWM ≥ {PUSH_STUCK_PWM} 持续 {PUSH_STUCK_SEC:g} s 走不到 {PUSH_STUCK_MOVE_DEG:g}°（推不动）、"
              f"回包中断 > {REPLY_TIMEOUT*1e3:.0f} ms。",
              (f"其他关节偏离参考 > {args.other_max_deg:g}° 也中止。" if args.other_max_deg > 0 else
               "其他关节受重力下沉不检查（只查堵转和回包）。"),
              "中止时先刹车、关节停住后保持在那里；如果还在抖，马上断 VM。电源开关放在手边。"]
    dirty = False
    paths = state_paths(args)
    for state_path in paths:
        prev_state = json.loads(state_path.read_text(encoding="utf-8")) if state_path.exists() else None
        if prev_state and not prev_state.get("clean", True):
            d = state_path.parent.parent if args.fake else state_path.parent
            who = f"（{d.name}）" if len(paths) > 1 else ""
            lines.append(f"!!! 上次运行结束时 P_ref 不是 0{who}（{prev_state.get('time')}：{prev_state.get('note')}）。"
                         "不断电直接运行，开头的全 0 会把关节拉回上次的上电位置。必须先断电重启再运行"
                         + ("（同一路 CAN 上的两只手臂都收这一帧 0x301，两只都要断电重启）。" if len(paths) > 1 else "。"))
            dirty = True
    if dirty and args.yes and not args.after_power_cycle:
        raise SystemExit("\n".join(lines) + "\n已断电重启的话，加 --after-power-cycle 再运行。")
    print("\n".join(lines))
    if not args.yes:
        ans = input("确认：本次上电后只用本工具发过命令（或刚重新上电）、关节周围安全。输入 yes 开始：")
        if ans.strip().lower() != "yes":
            raise SystemExit("已取消，没有发送任何帧。")


def plan_homing(args, rts, homed, test: JointRt, test_segs, answers, ffp=None):
    """读到上电位置后排好 回零 → 测试 →（--return-to-start 时）回上电位置，返回 (前段, 后段)。
    条件不满足时抛 Refused（这时什么都没动）。"""
    near = parse_start_near(args.start_near, [rt.joint for rt in rts.values()])
    for rt in rts.values():
        rt.origin_deg = rt.joint.raw_to_deg(rt.unwrap.first_raw)
        if rt.origin_deg is not None and rt.joint.name in near:
            # 单圈编码器每 360/gear° 重复一次：取离 --start-near 最近的那个
            period = 2 * rt.joint.unique_half_range_deg
            hint = near[rt.joint.name]
            rt.origin_deg += period * round((hint - rt.origin_deg) / period)
            if abs(rt.origin_deg - hint) > period / 4:
                raise Refused(f"{rt.joint.label}编码器判断在 {rt.origin_deg:+.1f}°，和 --start-near {hint:+g}° 差太多")
    driven_ids = {j.reply_id for j in homed} | {test.joint.reply_id}
    for rt in rts.values():          # 限位保护带；上电就在带里（比如肘停在 0° 端）时放宽到上电位置外 1°，只禁止再往里走
        j = rt.joint
        if rt.origin_deg is not None and j.min_deg is not None and j.max_deg is not None:
            driven = j.reply_id in driven_ids
            # 只保持、不动的关节会被别的关节甩动（11-04 第四只的肘从 +8.7° 被肩滚转甩到 +2.9°，两次中止），保护线放到限位本身；
            # 上电就在限位附近时再放宽 3°：被重力压到限位上（肘伸直贴着 0° 端、10-27 手转肩部两次中止）不算越界
            lo, hi = (j.min_deg + LIMIT_GUARD_DEG, j.max_deg - LIMIT_GUARD_DEG) if driven else (j.min_deg, j.max_deg)
            slack = 1.0 if driven else HELD_GUARD_SLACK_DEG
            rt.guard = (min(lo, rt.origin_deg - slack), max(hi, rt.origin_deg + slack))
    hrts = [rts[j.reply_id] for j in homed]
    if not hrts:
        return [], []
    lines = ["编码器判断的上电位置（离机械零点；正方向 = 编码器增大方向，joints.csv 里 direction -1 的关节反过来）："]
    for rt in hrts:
        j = rt.joint
        line = f"  {j.label} {id_text(j)}：{rt.origin_deg:+.1f}°（raw {rt.unwrap.first_raw}）"
        if j.name in near:
            line += f"，按 --start-near {near[j.name]:+g}° 选的"
        elif j.gear > 1:
            other = 2 * j.unique_half_range_deg - abs(rt.origin_deg)
            line += (f"。{j.gear:g}:1 单圈编码器分不清另一种可能：在零点另一侧 {other:.1f}°"
                     "——真是那样的话回零会把它推到限位")
        lines.append(line)
    print("\n".join(lines))
    far = [rt for rt in hrts if abs(rt.origin_deg - home_deg(rt.joint)) > args.home_max_deg and rt.joint.name not in near]
    if far:
        raise Refused("、".join(f"{rt.joint.label}在 {rt.origin_deg:+.1f}°，离回零目标 {home_deg(rt.joint):+g}° 太远" for rt in far)
                      + f"（超过 --home-max-deg {args.home_max_deg:g}°）。断电后把它放近一点再上电"
                      "（或确认安全后加大 --home-max-deg）")
    for rt in hrts:
        rt.base_deg = rt.origin_deg
    # 被测关节的目标换成相对会话零点的 count 后必须在 int16 内（P_ref 是 int16）
    rid = test.joint.reply_id
    reach = proto.INT16_MAX / test.cpd
    bad = [s.goals[rid] for s in test_segs if rid in s.goals and abs(s.goals[rid] - test.base_deg) > reach]
    if bad:
        raise Refused(f"目标 {bad[0]:+g}° 离上电位置（{test.base_deg:+.1f}°）超过 {reach:.0f}°，P_ref（int16）够不着。"
                      "断电后把关节放近零点再上电")
    prefix = []
    if any(rt.joint.gear > 1 for rt in hrts) and not args.yes:
        prefix.append(Confirm(answers, ">>> 和实际位置相符就输入 yes 开始回零（其他输入＝取消，关节不动）："))
    prefix += [Together([Move(rt.joint.reply_id, home_deg(rt.joint), args.home_speed, args.home_accel,
                              leash=home_leash_deg(rt.joint)) for rt in hrts], "回零", homing=True),
               Hold(args.home_hold, "回零后停稳")]
    suffix = []
    if args.return_to_start:
        def ret_leash(rt):            # 有补偿的关节不靠积分推，领先量不用那么大
            prm = (ffp or {}).get(rt.joint.reply_id)
            lsh = home_leash_deg(rt.joint)
            return min(lsh, RETURN_LEASH_DEG) if prm is not None and (prm.grav or any(prm.fric)) else lsh
        over = parse_return_joint(args.return_joint, [rt.joint for rt in hrts])
        default = (args.return_speed or args.home_speed, args.return_accel or args.home_accel)
        suffix.append(Together([Move(rt.joint.reply_id, rt.base_deg, *over.get(rt.joint.name, default),
                                     leash=ret_leash(rt)) for rt in hrts],
                               "回到上电位置", homing=True))
    return prefix, suffix


def run(args) -> int:
    if args.arm in RETIRED_ARMS and not args.fake:
        raise SystemExit(f"--arm {args.arm}：{RETIRED_ARMS[args.arm]}。")
    arms_csv = None
    if args.arm in DUAL_ARMS:                     # 两只手臂一起跑：各用自己的关节表和补偿参数
        if args.joints is not None or args.ff_config is not None:
            raise SystemExit(f"--arm {args.arm} 用各只手臂 config/armN/ 里的关节表和补偿参数，不能再给 --joints / --ff-config。")
        arms_csv = {a: str(FF_CONFIG.parent / f"arm{a}" / "joints.csv") for a in DUAL_ARMS[args.arm]}
        joints = proto.load_arms(arms_csv)
    else:
        cfg_dir = FF_CONFIG.parent / f"arm{args.arm}" if args.arm != "1" else FF_CONFIG.parent    # 第二、三只手臂：config/arm2/、arm3/
        if args.joints is None:
            args.joints = cfg_dir / "joints.csv"
        if args.ff_config is None:
            args.ff_config = cfg_dir / "host_ff.json"
        joints = proto.load_joints(args.joints)
    rts = {j.reply_id: JointRt(j) for j in joints}
    by_name = {j.name: j for j in joints}
    HOME_TO.clear()
    for item in (x.strip() for x in (args.home_to or "").split(",") if x.strip()):   # --home-to：回零目标改成给定角度
        nm, _, val = item.partition("=")
        if nm.strip() not in by_name or not val:
            raise SystemExit(f"--home-to 写法：关节名=角度，例如 shoulder_pitch=88（看不懂：{item}）")
        jt = by_name[nm.strip()]
        lo = jt.min_deg + LIMIT_MARGIN_DEG if jt.min_deg is not None else -math.inf
        hi = jt.max_deg - LIMIT_MARGIN_DEG if jt.max_deg is not None else math.inf
        if not lo <= float(val) <= hi:               # 2026-10-30 第二只换零位后照旧命令写 shoulder_pitch=88：回零把手臂抬向水平，到 +87° 中止
            raise SystemExit(f"--home-to {item}：超出{jt.label}允许范围 {lo:+g}..{hi:+g}°（joints.csv 的限位各留 {LIMIT_MARGIN_DEG:g}°）。"
                             "第二只手臂 2026-10-29 换零位后肩俯仰回零是 +10°，不用 --home-to")
        HOME_TO[nm.strip()] = float(val)
    specs = parse_multi(args.multi, joints, args.accel) if args.test == "multi" else []
    show_title, show_steps = load_show(args.script, joints, args.accel) if args.test == "show" else ("", [])
    if specs and args.joint is None:
        args.joint = specs[0].joint.name          # multi：记录名和“被测关节”用第一个
    if show_steps and args.joint is None:
        args.joint = show_steps[0].joint.name
    if args.joint not in by_name:
        raise SystemExit(f"--joint 必须是：{', '.join(by_name)}")
    test = rts[by_name[args.joint].reply_id]
    test_rid = test.joint.reply_id
    homed = home_set(args, joints, test.joint)
    if specs:                                     # 多关节测试：参与的关节都要回零（角度要相对机械零点）
        if args.home.strip().lower() == "none":
            raise SystemExit("multi 测试不能和 --home none 一起用。")
        nozero = [s.joint.label for s in specs if s.joint.zero_raw is None]
        if nozero:
            raise SystemExit(f"{'、'.join(nozero)} 在 joints.csv 里没有 zero_raw，不能参加 multi 测试。")
        names = {h.name for h in homed} | {s.joint.name for s in specs}
        homed = [j for j in joints if j.name in names]
    if show_steps:                                # 编排：用到的关节都回零
        if args.home.strip().lower() == "none":
            raise SystemExit("show 测试不能和 --home none 一起用。")
        names = {h.name for h in homed} | {s.joint.name for s in show_steps}
        homed = [j for j in joints if j.name in names]
    pose = parse_pose(args.pose, joints)
    if pose:
        if args.home.strip().lower() == "none":
            raise SystemExit("--pose 不能和 --home none 一起用（姿态角度要相对机械零点）。")
        clash = [n for n in pose if n == test.joint.name or any(s.joint.name == n for s in specs)]
        if clash:
            raise SystemExit(f"--pose 里的 {'、'.join(clash)} 正在被测试，不能同时指定保持姿态。")
        for n, deg in pose.items():
            jj = by_name[n]
            if jj.zero_raw is None:
                raise SystemExit(f"{jj.label} 在 joints.csv 里没有 zero_raw，不能用 --pose。")
            if jj.min_deg is not None and jj.max_deg is not None and not jj.min_deg + LIMIT_MARGIN_DEG <= deg <= jj.max_deg - LIMIT_MARGIN_DEG:
                raise SystemExit(f"--pose {n}={deg:g} 超出{jj.label}允许范围 {jj.min_deg + LIMIT_MARGIN_DEG:+g}..{jj.max_deg - LIMIT_MARGIN_DEG:+g}°")
        names = {h.name for h in homed} | set(pose)
        homed = [j for j in joints if j.name in names]
    homed_rids = {j.reply_id for j in homed}
    # 上位机补偿：回零的关节用 host_ff.json 里调好的参数（让它们稳稳停在零点），被测关节再叠加命令行
    if arms_csv:
        cfg = {f"a{a}_{n}": prm for a in arms_csv
               for n, prm in load_ff_config(FF_CONFIG.parent / f"arm{a}" / "host_ff.json").items()}
    else:
        cfg = load_ff_config(args.ff_config)
    ffp = {j.reply_id: cfg.get(j.name, FFParams()) for j in homed if j.reply_id != test_rid}
    ffp[test_rid] = ff_from_args(FFParams() if args.ignore_ff_config else cfg.get(test.joint.name, FFParams()), args)
    for name, key, val in parse_set(args.set, joints):      # --set：改任意关节的单个补偿参数（试参数用，不改 host_ff.json）
        r = by_name[name].reply_id
        if r not in ffp:
            raise SystemExit(f"--set {name}.{key}：{by_name[name].label} 没有在动/回零，不加补偿")
        ffp[r] = replace(ffp[r], **{key: val})
    track_max_by_name = {}
    for item in (x.strip() for x in (args.track_max_joint or "").split(",") if x.strip()):
        nm, _, val = item.partition("=")
        full = expand_names(nm.strip(), joints)    # 两只手臂一起跑时不带前缀 = 两只都设
        if not full or not val:
            raise SystemExit(f"--track-max-joint 写法：关节名=度数，例如 shoulder_pitch=16（看不懂：{item}）")
        for n in full:
            track_max_by_name[n] = float(val)
    if args.soft_stop is not None:                          # --soft-stop：所有加补偿的关节都用（0 = 都关）
        ffp = {r: replace(prm, soft_stop=args.soft_stop) for r, prm in ffp.items()}
    ffp = {r: prm for r, prm in ffp.items() if prm.active}
    answers: queue.Queue = queue.Queue()
    if show_steps:
        used = sorted({s.joint.name for s in show_steps}, key=list(by_name).index)
        test_segs = [(TrajLine(SHOW_TRAJ, by_name, f"连续轨迹编排：{show_title}") if SHOW_TRAJ else Timeline(show_steps, f"编排：{show_title}")),
                     Hold(args.dwell),
                     Together([Move(by_name[n].reply_id, home_deg(by_name[n]), 30.0, 200.0, smooth=True) for n in used],
                              "编排结束，回到零点")]
    else:
        test_segs = (build_multi_segments(args, specs) if specs else
                     build_test_segments(args, test_rid, answers, home_deg(test.joint) if test_rid in homed_rids else 0.0))
    preflight(args, test, homed, test_segs, ffp, specs, show_steps, show_title)

    if args.fake:
        bus = FakeArm(joints, args.fake_stick)
    elif args.iface:
        import socketcan_bus
        bus = socketcan_bus.SocketCanFD(args.iface)
    else:
        bus = hc.HCanFD(channel=args.channel, nominal_baud=1_000_000, data_baud=4_000_000)
    print(f"通道已打开：{bus.timing_text()}")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir(args).mkdir(parents=True, exist_ok=True)
    csv_path = out_dir(args) / (f"run_multi_{stamp}.csv" if specs else f"run_show_{stamp}.csv" if show_steps
                                else f"run_{args.joint}_{args.test}_{stamp}.csv")
    meta_path = csv_path.with_suffix(".json")
    driven_states = state_paths(args, driven_only=True)
    for p_ in driven_states:
        save_state(p_, False, "运行中", {"log": str(csv_path)})
    if args.after_power_cycle:                    # 断电重启过：同一路 CAN 上没在测的那只手臂也从头开始
        for p_ in state_paths(args):
            if p_ not in driven_states and p_.exists() and not json.loads(p_.read_text(encoding="utf-8")).get("clean", True):
                save_state(p_, True, f"断电重启（{stamp} 运行时加了 --after-power-cycle）", {"log": str(csv_path)})
    fcsv = open(csv_path, "w", newline="", encoding="utf-8")
    w = csv.writer(fcsv)
    # 后四列：起步力状态（方向，0＝没加）、这一帧实际追加的起步力、候选“进度”判据状态（方向，0＝没触发）、积分转进前馈的量
    w.writerow(["t", "hw_us", "id", "raw", "speed", "err", "integ", "p_ref", "v_ff", "pwm_ff", "pos", "pwm_est",
                "stick", "stick_pwm", "cand", "carry_pwm"])
    lock = threading.Lock()
    stop = threading.Event()
    t_base = time.perf_counter()

    rx_map = collections.defaultdict(list)     # 回包 CAN ID → 这一帧里的关节（共用一块板时两个，各有字节偏移）
    for rt_ in rts.values():
        rx_map[rt_.joint.rx_id].append(rt_)

    def rx_loop():
        buf = (hc.CanFDMsg * 256)()
        while not stop.is_set():
            n = bus.receive(buf, 256, 20)
            if n <= 0:
                continue
            now = time.perf_counter()
            with lock:
                for i in range(n):
                    m = buf[i]
                    if m.FrameType & hc.FRAME_TX or m.ID not in rx_map:
                        continue
                    length = hc.DLC_TO_LEN[m.DLC & 0x0F]
                    for rt in rx_map[m.ID]:
                        off = rt.joint.fb_offset
                        if length < off + proto.FEEDBACK_MIN_LEN:
                            continue
                        fb = proto.orient_feedback(proto.decode_feedback(bytes(m.Data[off:off + 8])), rt.joint)
                        if rt.unwrap is None:
                            rt.unwrap = proto.Unwrapper(fb.angle_raw)
                        rt.unwrap.update(fb.angle_raw)
                        rt.fb, rt.last_t = fb, now
                        rt.hist.append((m.TimeStamp, rt.pos))
                        pwm = fw_pwm(fb, rt.joint, rt.pwm_ff)
                        w.writerow([f"{now - t_base:.6f}", m.TimeStamp, f"0x{rt.joint.reply_id:03X}", fb.angle_raw, fb.speed_raw,
                                    fb.pi_error, fb.pi_integral, rt.p_ref,
                                    rt.v_ff if rt.v_log is None else rt.v_log, rt.pwm_ff, rt.pos, pwm,
                                    rt.stick_dir if rt.stick_on else 0, int(round(rt.dbg_stick_pwm)),
                                    rt.prog_dir if rt.prog_on else 0, int(round(rt.dbg_carry))])

    threading.Thread(target=rx_loop, daemon=True).start()
    if args.test == "points" or not args.yes:      # 标定点的实测值、回零前的确认都从这里读
        def input_loop():
            for line in sys.stdin:
                answers.put(line.strip())
            answers.put(None)                       # 输入结束（管道读完 / Ctrl+Z）
        threading.Thread(target=input_loop, daemon=True).start()

    msg = hc.make_fd_message(proto.COMMAND_ID, bytes(proto.COMMAND_LEN))
    period = 1.0 / args.rate
    sends, events = [], []

    def move_hook(m, refs):
        prm = ffp.get(m.rid)
        if prm is not None and any(prm.end_bias) and m.leash is None and not m.biased and args.test != "points":
            d0 = m.target - refs[m.rid]
            if abs(d0) >= BOOST_MIN_DEG:
                m.target += prm.end_bias[0] if d0 > 0 else -prm.end_bias[1]
                m.biased = True
        boost_hook(m, refs)

    def boost_hook(m, refs):
        """自动提速：路径上重力顺着运动方向拉（按此刻其余关节的实测角算）的路段够长，就把这一步提到 assist_boost。"""
        rt, prm = rts.get(m.rid), ffp.get(m.rid)
        if m.leash is not None or prm is None or not prm.assist_boost or rt is None or rt.origin_deg is None:
            return
        p0 = refs[m.rid]
        d = abs(m.target - p0)
        if d < BOOST_MIN_DEG + BOOST_END_DEG or m.speed >= prm.assist_boost or m.speed < BOOST_MIN_SPEED:
            return                            # 慢速的回零/归位/移到姿态（≤30°/s）不提速
        sgn = 1.0 if m.target > p0 else -1.0
        others = others_by_arm(rts)[rt.joint.arm]
        # 预判：耦合的那个关节（肩俯仰）如果正在走、或在这步走完之前要开始走，也按它的目标角算，取最不利的
        cands = [others]
        cj = by_name_rt.get(rt.joint.prefix + prm.grav_cos_joint) if prm.grav_cos_joint else None
        if cj is not None and cj.origin_deg is not None:
            t_est = d / max(m.speed, 1.0) + 2.0 * m.speed / max(m.accel, 1.0)
            tgts = []
            if isinstance(seg, Timeline):
                act = seg.active.get(cj.joint.reply_id)
                if act is not None:
                    tgts.append(act.target)
                rel = time.perf_counter() - seg.t0
                tgts += [st.to for st in seg.queue.get(cj.joint.reply_id, ()) if st.at <= rel + t_est]
            elif isinstance(seg, Together):
                tgts += [mm.target for mm in seg.moves if mm.rid == cj.joint.reply_id]
            for x in tgts:
                cands.append(dict(others, **{cj.joint.base_name: x - cj.base_deg + cj.origin_deg}))
        n = int(d - BOOST_END_DEG)
        assisted = max(sum(1 for i in range(n + 1)
                           if -prm.static(p0 + sgn * i - rt.base_deg + rt.origin_deg, oth) * sgn > BOOST_ASSIST_PWM)
                       for oth in cands)
        if assisted < BOOST_MIN_DEG:
            return
        old = (m.speed, m.accel)
        k = 2.0 if m.smooth else 1.0          # 平滑曲线：加速 + 减速共走 2v²/a（梯形 v²/a）
        need = k * prm.assist_boost ** 2 / ((1.0 - BOOST_CRUISE_FRAC) * d)
        m.speed = prm.assist_boost
        m.accel = min(max(m.accel, need), max(m.accel, prm.assist_boost_accel))
        m.boosted = True
        events.append({"t": time.perf_counter() - t_base, "event": "boost", "joint": rt.joint.name,
                       "from": p0 - rt.base_deg + rt.origin_deg, "to": m.target - rt.base_deg + rt.origin_deg,
                       "speed": [old[0], m.speed], "accel": [old[1], m.accel], "assisted_deg": assisted})
        print(f"    {rt.joint.label}：重力顺着拉 {assisted}°，这一步提速 {old[0]:.0f} → {m.speed:.0f}°/s"
              f"（加速度 {old[1]:.0f} → {m.accel:.0f}）", flush=True)

    by_name_rt = {rt_.joint.name: rt_ for rt_ in rts.values()}

    def on_soft_stop(rt, s, over, now):
        events.append({"t": now - t_base, "event": "soft_stop", "joint": rt.joint.name,
                       "target": s["target"] - rt.base_deg + (rt.origin_deg or 0.0),
                       "accepted": (s["ref"] - s["target"]) * s["dir"], "overshoot": over})
    seg = None
    global MOVE_HOOK
    MOVE_HOOK = move_hook
    abort = cancel = None
    moved = False                 # 已经开始回零 / 测试：此后 Ctrl+C 算中止
    t_moved = None                # 开始回零 / 测试的时刻（前馈从这时起渐增）
    last_step_size = 0.0
    next_status = 0.0
    next_progress = 0.0           # 回零时每 2 s 打印一次进度

    def send():
        cmds = {rt.joint.slot: proto.orient_command(rt.joint, rt.p_ref, rt.v_ff, rt.pwm_ff) for rt in rts.values()}
        ctypes.memmove(msg.Data, proto.encode_command(cmds), proto.COMMAND_LEN)
        t = time.perf_counter()
        ok = bus.transmit(ctypes.byref(msg), 1, 100) == 1
        sends.append((t, time.perf_counter() - t, ok))

    try:
        with windows_timer_resolution():
            # 1) 全 0 保持，等所有关节回包，记下会话零点
            t_wait = time.perf_counter() + 1.5
            next_t = time.perf_counter()
            while True:
                send()
                with lock:
                    missing = [rt.joint.label for rt in rts.values() if rt.fb is None]
                if not missing:
                    break
                if time.perf_counter() > t_wait:
                    abort = f"1.5 s 内没有收到 {', '.join(missing)} 的回包"
                    break
                next_t += period
                wait_until(next_t)
            if abort is None:
                origins = {f"0x{rt.joint.reply_id:03X}": rt.unwrap.first_raw for rt in rts.values()}
                print(f"所有关节已回包，会话零点（编码器原始值）：{origins}")
                events.append({"t": time.perf_counter() - t_base, "event": "start", "origins": origins})
                # 2) 判断离机械零点多远，排好 回零 → 测试 → 回上电位置
                prefix, suffix = plan_homing(args, rts, homed, test, test_segs, answers, ffp)
                pose_pre, pose_post = [], []
                if pose:            # 其余关节先移到指定姿态并保持，测完移回零点
                    pr = {n: by_name[n].reply_id for n in pose}
                    # 低速会一级一级卡的关节至少用 POSE_MIN_SPEED，各走各的；去时肩俯仰最后动、回来时肩俯仰先动
                    # （肩俯仰动时肘别在下端，见 show_risks）
                    def pose_move(n, target):
                        return Move(by_name[n].reply_id, target, max(args.pose_speed, POSE_MIN_SPEED.get(by_name[n].base_name, 0.0)),
                                    POSE_ACCEL, smooth=True)
                    first = [n for n in pose if by_name[n].base_name != "shoulder_pitch"]
                    last = [n for n in pose if by_name[n].base_name == "shoulder_pitch"]
                    if args.seated:
                        pose_pre, pose_post = seated_pose_plan(pose, by_name, test.joint, pose_move)
                    else:
                        for grp, lab in ((first, "移到姿态 "), (last, "移到姿态 ")):
                            if grp:
                                pose_pre.append(Together([pose_move(n, pose[n]) for n in grp],
                                                         lab + "、".join(f"{by_name[n].label} {pose[n]:+g}°" for n in grp)))
                    pose_pre.append(Hold(1.0, "姿态停稳"))
                    for grp in ((last, first) if not args.seated else ()):
                        if grp:
                            pose_post.append(Together([pose_move(n, home_deg(by_name[n])) for n in grp],
                                                      "回到零点 " + "、".join(by_name[n].label for n in grp)))
                segs = prefix + pose_pre + test_segs + pose_post + suffix + [Hold(1.0, "结束前保持")]
                refs = {rid: rt.base_deg for rid, rt in rts.items()}
            # 3) 逐段执行
            seg_i, seg, done = -1, None, True
            while abort is None:
                now = time.perf_counter()
                if done:
                    seg_i += 1
                    if seg_i >= len(segs):
                        break
                    seg = segs[seg_i]
                    moved = moved or not isinstance(seg, Confirm)
                    if moved and t_moved is None:
                        t_moved = now
                    # 每段移动开始时，设了 reset_i 的关节清一次积分（V_ff 发哨兵值 10000），不把上一段剩下的积分带进来
                    for r in seg.goals:
                        if r in ffp and ffp[r].reset_i and isinstance(seg, (Move, Step, Together)):
                            rts[r].reset_pending = True
                    last_step_size = abs(seg.target - refs[test_rid]) if isinstance(seg, Step) else 0.0
                    seg.start(now, refs)
                    events.append({"t": now - t_base, "event": "segment", "index": seg_i, "label": seg.label,
                                   "type": type(seg).__name__, "target": seg.goals.get(test_rid, refs[test_rid]),
                                   "targets": {rts[r].joint.name: g for r, g in seg.goals.items()}})
                    if not isinstance(seg, (Ask, Confirm)):
                        print(f"[{now - t_base:6.1f}s] 第 {seg_i + 1}/{len(segs)} 段：{seg.label}", flush=True)
                with lock:
                    pos = {rid: rt.pos_deg() for rid, rt in rts.items()}
                out, done = seg.sample(now, pos)
                for r in getattr(seg, "started_now", ()):      # 编排里某个关节刚开始一步：同样清一次积分
                    if r in ffp and ffp[r].reset_i:
                        rts[r].reset_pending = True
                if done and isinstance(seg, Confirm) and not seg.ok:
                    cancel = "回零前没有输入 yes"
                    break
                if done and isinstance(seg, Ask):
                    raw = test.fb.angle_raw
                    events.append({"t": now - t_base, "event": "measured", "target": seg.p,
                                   "encoder_deg": pos[test_rid], "raw": raw, "answer": seg.answer})
                    print(f"    记录：目标 {seg.p:+.1f}°，编码器 {pos[test_rid]:+.2f}°，raw {raw}，你输入：{seg.answer!r}")
                with lock:
                    others = others_by_arm(rts)     # 给重力耦合项用（每只手臂只看自己的关节）
                    if isinstance(bus, FakeArm):
                        bus.in_traj = isinstance(seg, TrajLine)
                    for rid, rt in rts.items():
                        p, v = out.get(rid, (refs[rid], 0.0))
                        # 终点软停止只用于一步一步的段；连续轨迹里参考速度碰巧为 0（慢处、拐点、限位平台）不是终点，
                        # 用了会让参考跳到关节位置再跳回来（最多 soft_stop°）
                        if (rid in ffp and ffp[rid].soft_stop and not (isinstance(seg, Together) and seg.homing)
                                and not isinstance(seg, TrajLine)):
                            p = soft_stop_ref(rt, ffp[rid].soft_stop, p, v, pos[rid], now, on_soft_stop)
                            if isinstance(seg, Timeline) and seg.active.get(rid) is None and rid in seg.cur:
                                seg.cur[rid] = p          # 编排里这个关节空闲：下一步从停下的位置出发
                        refs[rid] = p
                        rt.p_ref = proto.clamp_int16((p - rt.base_deg) * rt.cpd)
                        rt.v_ff = int(round(v * rt.cpd / proto.SPEED_RAW_COUNTS_PER_S)) if args.vff else 0
                        carry_s = ffp[rid].i_carry if rid in ffp else 0.0
                        rt.traj = isinstance(seg, TrajLine)
                        rt.traj_t = now - seg.t0 if rt.traj else 0.0
                        rt.dbg_carry = 0.0
                        if rt.traj and carry_s <= 0:
                            carry_s = TRAJ_I_CARRY
                        if rt.reset_pending:
                            rt.take_integral(now, carry_s)
                            rt.v_ff, rt.reset_pending = proto.INTEGRAL_RESET_VFF, False
                        if isinstance(seg, HandFree) and rid == test_rid:    # 手转：每帧清积分、不加前馈
                            rt.v_ff, rt.pwm_ff = proto.INTEGRAL_RESET_VFF, 0
                            continue
                        if rid in ffp and moved:        # 确认回零之前不加前馈
                            ff = joint_ff(rt, ffp[rid], p, v, p - pos[rid], now, seg is segs[-1], others[rt.joint.arm])
                            ff *= min(1.0, (now - t_moved) / FF_RAMP_IN)
                            cap = ffp[rid].ff_max
                            rt.pwm_ff = int(round(max(-cap, min(cap, ff))))
                            for t_ev, name_ev, info_ev in rt.dbg_events:
                                events.append({"t": t_ev - t_base, "event": name_ev, "joint": rt.joint.name, **info_ev})
                            rt.dbg_events.clear()
                        # i_free：参考在动时（回零牵引、最后保持段除外）每帧清固件积分；固件收到哨兵后这一帧按 V_ff=0 算，
                        # 速度环 P 少了 V_ff·kp>>20，在 PWM_ff 里补回去
                        rt.v_log = None
                        # 连续轨迹里关节卡住（起步力已加上）时不清积分：参考一直在走，不清的话固件积分才能把它推上去（同一步一步编排停住时）
                        if (rid in ffp and moved and ffp[rid].i_free and v != 0 and seg is not segs[-1]
                                and not (rt.traj and rt.stick_on)
                                and not (isinstance(seg, Together) and seg.homing)
                                and rt.v_ff != proto.INTEGRAL_RESET_VFF):
                            comp = rt.v_ff * rt.joint.fw_spd_kp / (1 << 20)
                            rt.take_integral(now, carry_s)
                            rt.v_log, rt.v_ff = rt.v_ff, proto.INTEGRAL_RESET_VFF
                            rt.pwm_ff = proto.clamp_int16(max(-5999, min(5999, rt.pwm_ff + comp)))
                        if carry_s > 0 and moved:       # 清掉的积分顺着运动方向时转进前馈，渐减到 0
                            rt.dbg_carry = rt.carry_now(now, carry_s, v)
                            rt.pwm_ff = proto.clamp_int16(max(-5999, min(5999, rt.pwm_ff + rt.dbg_carry)))
                send()
                # 安全检查
                with lock:
                    for rt in rts.values():
                        j = rt.joint
                        if now - rt.last_t > REPLY_TIMEOUT:
                            abort = f"{j.label} {1e3 * (now - rt.last_t):.0f} ms 没有回包"
                            break
                        err = rt.pos_deg() - refs[j.reply_id]
                        driven = rt is test or j.reply_id in homed_rids     # 本工具在动的关节；其余只保持
                        base_tol = track_max_by_name.get(j.name, args.track_max_deg)
                        tol = (base_tol + 0.5 * last_step_size if rt is test else
                               base_tol if driven else args.other_max_deg)
                        if isinstance(seg, Together) and seg.homing and j.reply_id in seg.goals:   # 牵引回零：允许落后到领先量 + 3°
                            tol = max(tol, home_leash_deg(j) + 3.0)
                        if (driven or args.other_max_deg > 0) and abs(err) > tol:
                            abort = f"{j.label} 偏离参考 {err:+.1f}°（参考 {refs[j.reply_id]:+.1f}°）"
                            break
                        spd = abs(rt.fb.speed_raw) * proto.SPEED_RAW_COUNTS_PER_S / rt.cpd
                        if driven and spd > args.max_speed:
                            abort = f"{j.label} 速度 {spd:.0f}°/s 超过 {args.max_speed:g}°/s"
                            break
                        if driven and spd > OSC_MIN_DPS:       # 振荡：高速下来回换向（小臂 10-17 的速度环自激）
                            sgn = 1 if rt.fb.speed_raw > 0 else -1
                            if rt.osc_sign and sgn != rt.osc_sign:
                                rt.osc_rev.append(now)
                            rt.osc_sign = sgn
                        while rt.osc_rev and now - rt.osc_rev[0] > OSC_WINDOW:
                            rt.osc_rev.popleft()
                        if driven and args.osc_max and len(rt.osc_rev) >= args.osc_max:
                            abort = (f"{j.label} 振荡：{OSC_WINDOW:g} s 内以 >{OSC_MIN_DPS:g}°/s 来回换向 "
                                     f"{len(rt.osc_rev)} 次")
                            break
                        a = rt.abs_deg()
                        g = rt.guard
                        # 回上电位置后的“结束前保持”同样放宽（10-29 第三只的肘回到上电位置 −14/−15° 时冲过 1.1～1.4°，保持段按 1° 中止）
                        if g is not None and ((isinstance(seg, Together) and seg.homing)
                                              or (args.return_to_start and isinstance(seg, Hold) and seg is segs[-1])):
                            # 回零 / 回上电位置都从上电位置出发或回到它：上电就在保护带里（肘贴着 0° 端）时只差 1°，
                            # 起步前被压进去一点或冲过一点就会被判越界（10-27 肘 +0.1°、−0.5° 两次中止）
                            g = (min(g[0], rt.origin_deg - HELD_GUARD_SLACK_DEG), max(g[1], rt.origin_deg + HELD_GUARD_SLACK_DEG))
                        if a is not None and g is not None and not g[0] <= a <= g[1]:
                            abort = f"{j.label} 到了 {a:+.1f}°，超出允许范围 {g[0]:+.1f}..{g[1]:+.1f}°（离限位太近）"
                            break
                        pwm = fw_pwm(rt.fb, j, rt.pwm_ff)
                        if rt.push_stuck(now, pwm):
                            abort = (f"{j.label} 推不动：PWM {pwm:+d}，{PUSH_STUCK_SEC:g} s 走不到 {PUSH_STUCK_MOVE_DEG:g}°"
                                     f"（参考 {refs[j.reply_id]:+.1f}°，实际 {rt.pos_deg():+.1f}°）")
                            break
                        if abs(rt.fb.pi_integral) >= STALL_FRACTION * j.i_limit and abs(err) > STALL_ERR_DEG:
                            rt.stall_since = rt.stall_since or now
                            if now - rt.stall_since > args.stall_sec:
                                abort = (f"{j.label} 积分 {rt.fb.pi_integral}（限幅 {j.i_limit}）、偏离 {err:+.1f}° "
                                         f"持续 {args.stall_sec:g} s（堵转）")
                                break
                        else:
                            rt.stall_since = None
                if abort is None and isinstance(seg, Together) and seg.homing:
                    stuck = seg.stuck(now, HOME_STUCK_SEC)
                    if stuck:
                        abort = ("回零推不动：" + "、".join(f"{rts[r].joint.label}停在 {pos[r]:+.1f}°（参考 {refs[r]:+.1f}°）"
                                                         for r in stuck) + f" 超过 {HOME_STUCK_SEC:g} s")
                    elif now >= next_progress:
                        print("    回零中：" + "，".join(f"{rts[r].joint.label} {pos[r]:+.1f}° → {g:+.1f}°"
                                                      for r, g in seg.goals.items()), flush=True)
                        next_progress = now + 2.0
                if now >= next_status:
                    st = bus.status()
                    if st is not None and st.BusStatus & 0x06:
                        abort = f"CAN 总线异常：{bus.status_text()}"
                    next_status = now + 0.5
                next_t += period
                if time.perf_counter() > next_t + period:
                    next_t = time.perf_counter()
                wait_until(next_t)
    except Refused as e:
        cancel = str(e)
    except KeyboardInterrupt:
        if moved:
            abort = INTERRUPT_REASON[0]
        else:
            cancel = INTERRUPT_REASON[0]
    finally:
        MOVE_HOOK = None
        if os.name == "posix":            # 刹车、写记录、写状态文件时不再被 SIGTERM / SIGHUP / Ctrl+C 打断
            for s_ in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(s_, signal.SIG_IGN)
        if abort:
            # 先刹住再保持。被测关节：每帧 P_ref = 实测位置、V_ff = 10000（清积分），固件位置环不出力、速度环只剩
            # P 项，把关节刹住；其余关节在中止那一刻定住（它们靠积分扛重力，跟随会让死区清掉积分而下垂）。
            # 所有关节都静止 ABORT_STILL_SEC（或最多 ABORT_BRAKE_SEC）后，被测关节也定在那里，V_ff = 0，连发 0.5 s。
            # PWM_ff 只保留重力/回中项（不然会掉下来）。以前在中止那一刻直接定住：2026-10-17 小臂速度环自激 ±10°、
            # 9 Hz，定住后一直振、程序退出后也停不下来；固件仿真里只跟随不清积分也常停不下来，跟随 + 清积分 0.3 s 内停住。
            def hold(rt, follow):
                if rt.pos is not None:
                    rt.p_ref = proto.clamp_int16(rt.pos)
                rt.v_ff = proto.INTEGRAL_RESET_VFF if follow else 0
                rt.pwm_ff = 0
                if rt.joint.reply_id in ffp and moved and rt.pos is not None and rt.origin_deg is not None:
                    rt.pwm_ff = int(round(ffp[rt.joint.reply_id].static(rt.abs_deg(), others_by_arm(rts)[rt.joint.arm])))
            with lock:
                for rt in rts.values():
                    hold(rt, False)
            t_brake = time.perf_counter()
            still_since = None
            while True:
                now = time.perf_counter()
                with lock:
                    hold(test, True)
                    fastest = max((abs(v) for v in (rt.speed_dps(0.04) for rt in rts.values()) if v is not None),
                                  default=0.0)
                send()
                still_since = None if fastest > ABORT_STILL_DPS else (still_since or now)
                if (still_since and now - still_since >= ABORT_STILL_SEC) or now - t_brake > ABORT_BRAKE_SEC:
                    break
                time.sleep(period)
            with lock:
                hold(test, False)
            events.append({"t": time.perf_counter() - t_base, "event": "abort_hold",
                           "brake_s": time.perf_counter() - t_brake, "still": bool(still_since)})
            t_end = time.perf_counter() + 0.5
            while time.perf_counter() < t_end:
                send()
                time.sleep(period)
        stop.set()
        time.sleep(0.05)
        bus.close()
        fcsv.close()
        iv = [(b[0] - a[0]) * 1e3 for a, b in zip(sends, sends[1:])]
        dur = [s[1] * 1e3 for s in sends]
        timing = {"sends": len(sends), "send_fail": sum(1 for s in sends if not s[2]),
                  "interval_ms_p50": percentile(iv, 0.5), "interval_ms_p99": percentile(iv, 0.99),
                  "interval_ms_max": max(iv) if iv else None, "call_ms_p99": percentile(dur, 0.99)}
        meta = {"test": args.test, "joint": args.joint, "arm": args.arm,
                "joints_csv": str(args.joints) if args.joints else None, "arms_csv": arms_csv,
                "ff_config": str(args.ff_config) if args.ff_config else None, "rate": args.rate, "vff": args.vff, "abort": abort,
                "cancel": cancel, "home": [j.name for j in homed],
                "joints": {rt.joint.name: {"reply_id": f"0x{rt.joint.reply_id:03X}",
                                           "origin_raw": rt.unwrap.first_raw if rt.unwrap else None,
                                           "origin_deg": rt.origin_deg, "base_deg": rt.base_deg}
                           for rt in rts.values()},
                "args": {k: v for k, v in vars(args).items() if isinstance(v, (int, float, str, bool, type(None)))},
                "gains": {"KP": test.joint.fw_pos_kp, "KD": test.joint.fw_pos_kd, "kp": test.joint.fw_spd_kp,
                          "ki": test.joint.fw_spd_ki},
                "gear": test.joint.gear, "ff": {rts[r].joint.name: asdict(prm) for r, prm in ffp.items()},
                "events": events, "timing": timing,
                "pose": pose,
                "show": ({"title": show_title, "moves": [
                    {"t": t0 - t_base, "joint": st.joint.name, "to": st.to, "speed": st.speed, "accel": st.accel,
                     "note": st.note}
                    for seg_ in segs if isinstance(seg_, Timeline) for t0, st in seg_.log]} if show_steps else None),
                "multi": [{"joint": s.joint.name, "center": s.center, "amp": s.amp, "speed": s.speed, "accel": s.accel}
                          for s in specs]}
        meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
        if abort:
            for p_ in driven_states:
                save_state(p_, False, f"中止：{abort}", {"log": str(csv_path)})
            print(f"\n!!! 已中止：{abort}。关节已刹住并保持在当前位置（如果还在抖，马上断 VM）。下次运行前请先断电重启。")
        elif cancel:
            for p_ in driven_states:
                save_state(p_, True, f"取消（没有运动）：{cancel}", {"log": str(csv_path)})
            print(f"\n已取消：{cancel}。\n没有运动，所有关节保持在上电位置，下次运行不必重新上电。")
        else:
            # P_ref 都在固件死区内才算回到会话零点：下次开头的全 0 不会让关节动
            off = [rt.joint.label for rt in rts.values() if abs(rt.p_ref) >= FW_DEADBAND]
            for p_, arm_ in zip(driven_states, DUAL_ARMS.get(args.arm, (args.arm,))):
                off_ = [rt.joint.label for rt in rts.values()
                        if abs(rt.p_ref) >= FW_DEADBAND and (rt.joint.arm == arm_ or not rt.joint.arm)]
                if off_:
                    save_state(p_, False, f"正常结束，{'、'.join(off_)}停在零点（P_ref≠0）", {"log": str(csv_path)})
                else:
                    save_state(p_, True, "正常结束，P_ref 全 0", {"log": str(csv_path)})
            if off:
                print(f"\n测试完成：{'、'.join(off)}停在机械零点并保持。下次运行前请先断电重启。")
            else:
                print("\n测试完成：" + ("回零的关节已回到上电位置。" if homed else "被测关节已回到 0 并保持。")
                      + "下次运行不必重新上电。")
        print(f"发送 {timing['sends']} 帧，失败 {timing['send_fail']}；发送间隔 p50 {timing['interval_ms_p50']:.2f} ms、"
              f"p99 {timing['interval_ms_p99']:.2f} ms、最大 {timing['interval_ms_max'] or float('nan'):.1f} ms")
        print(f"记录：{csv_path}\n      {meta_path}")
    return 2 if abort else (1 if cancel else 0)


def make_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("test", choices=["steps", "sweep", "points", "home", "hand", "multi", "show"])
    p.add_argument("--joint", help="关节名，见 config/joints.csv，例如 shoulder_roll（multi 测试可不给）")
    p.add_argument("--multi", help="multi：各关节 关节:中心:幅度:速度[:加速度]，逗号分隔，例如 \"shoulder_pitch:0:25:60,elbow:35:-25:80\"（幅度为负＝先往负方向）")
    p.add_argument("--targets", help="目标角度列表（°），steps/points 用，例如 \"2,0,-2,0\"")
    p.add_argument("--hold", type=float, default=2.0, help="steps：每个目标保持秒数")
    p.add_argument("--step-speed", type=float, help="steps：不直接跳，按这个速度 °/s 平滑走到每个目标再保持（肩俯仰扛重力用）")
    p.add_argument("--amp", type=float, default=10.0, help="sweep：往返幅度 °")
    p.add_argument("--speeds", default="5,10,20", help="sweep：速度列表 °/s")
    p.add_argument("--accels", help="sweep：每个速度各自的加速度 °/s²（和 --speeds 一一对应；不给就都用 --accel），测速度极限时用")
    p.add_argument("--cycles", type=int, default=2, help="sweep：每个速度往返次数")
    p.add_argument("--dwell", type=float, default=1.0, help="sweep：两端停留秒数")
    p.add_argument("--speed", type=float, default=10.0, help="points：移动速度 °/s")
    p.add_argument("--accel", type=float, default=40.0, help="移动加速度 °/s²（--smooth 时是峰值）")
    p.add_argument("--smooth", action="store_true",
                   help="加减速用平滑曲线：加速度从 0 渐升到 --accel 再回 0，不突变，起停冲击小")
    p.add_argument("--no-vff", dest="vff", action="store_false", help="移动时不下发速度前馈 V_ff")
    p.add_argument("--home", default="test",
                   help="回零的关节：test（默认，只有被测关节）、all（标了零点的都回，肩俯仰除外）、"
                        "none（不回零，角度相对上电姿态），或关节名列表，如 elbow,upper_arm")
    p.add_argument("--home-speed", type=float, default=10.0, help="回零速度 °/s")
    p.add_argument("--home-accel", type=float, default=20.0, help="回零加速度 °/s²")
    p.add_argument("--home-hold", type=float, default=1.0, help="回零后停稳秒数")
    p.add_argument("--return-speed", type=float, help="--return-to-start 回上电位置的速度 °/s（默认同 --home-speed；"
                   "小臂 30°/s 回去会一停一冲，回零用 30 时这里给 10）")
    p.add_argument("--return-accel", type=float, help="回上电位置的加速度 °/s²（默认同 --home-accel）")
    p.add_argument("--return-joint", help="个别关节回上电位置用自己的速度/加速度，例如 a2_forearm=10/20（第二只小臂快了会一停一冲）")
    p.add_argument("--home-max-deg", type=float, default=45.0,
                   help="上电位置离零点超过它就不回零（肩滚转 3:1 只能在 ±60° 内判断）")
    p.add_argument("--start-near", help="上电时关节大概在哪，如 shoulder_roll=85（停在大角度断电后用）")
    p.add_argument("--home-to", help="回零目标改成给定角度（代替机械零点），如 shoulder_pitch=88：肩俯仰垂着、带补偿保持，不先抬到水平")
    p.add_argument("--return-to-start", action="store_true",
                   help="测完回到上电位置（P_ref 全 0，下次不必重新上电）；默认停在零点")
    p.add_argument("--center", type=float, help="sweep 往返中心 °（默认回零目标；肘 0~90° 时如 45）")
    g = p.add_argument_group("上位机补偿（默认取 config/host_ff.json 里该关节调好的值，命令行给了就覆盖被测关节）")
    g.add_argument("--ff-config", type=Path, help="各关节补偿参数文件（默认 config/host_ff.json；--arm N 时 config/armN/host_ff.json）")
    g.add_argument("--ignore-ff-config", action="store_true", help="被测关节不用 host_ff.json，从零开始（辨识新关节用）")
    g.add_argument("--fric-ff", help="摩擦前馈，如 300 或 \"340,650\"（正向,反向）")
    g.add_argument("--fric-ramp", type=float, help="参考速度低于它（°/s）时摩擦项按比例减小，起停不突跳")
    g.add_argument("--visc-ff", help="速度项 PWM/(°/s)，如 2.6 或 \"1,2\"（正向,反向）")
    g.add_argument("--grav-ff", type=float, help="重力项幅值：G·sin(θ − grav-zero-deg)")
    g.add_argument("--grav-zero-deg", type=float, help="重力力矩为零（自然下垂）时的关节角，肩俯仰（零点水平）用 -90")
    g.add_argument("--spring-ff", type=float, help="回中负载 PWM/°")
    g.add_argument("--damp-ff", type=float, help="主动阻尼：-它×(实测速度-参考速度)")
    g.add_argument("--damp-window", type=float, help="阻尼用的速度拟合窗口 s（肩俯仰 0.04）")
    g.add_argument("--damp-max", type=float, help="阻尼项限幅 PWM（肩俯仰 600）")
    g.add_argument("--stiction-ff", help="起步补偿：卡住落后时再加的 PWM，如 \"50,200\"（正向,反向）")
    g.add_argument("--stick-window", type=float, help="起步补偿判断“没动”用的速度拟合窗口 s（肩俯仰 0.06）")
    g.add_argument("--stick-vel", type=float, help="起步补偿：实测速度低于它算没动 °/s（肩俯仰 8）")
    g.add_argument("--grav-cos", help="重力项再乘 (1−比例)+比例·cos(该关节实测角 − 零角)，写法 关节名[:零角[:比例]]，例如 shoulder_roll:0:0.71；\"\" 关掉")
    g.add_argument("--stick-ramp", type=float, help="起步力从 0 渐增到满值的时间 s（0＝一下加满）；肘 0.2")
    g.add_argument("--soft-stop", type=float, help="终点软停止（所有加补偿的关节）：冲过目标不超过它（°）就地停下、不拉回，"
                   "求丝滑；0 = 关。单个关节用 --set \"elbow.soft_stop=3\"")
    g.add_argument("--assist-boost", type=float, help="重力顺着运动方向拉的那步移动自动提速到它 °/s（肩滚转 140）；"
                   "编排里给肩滚转用 --set \"shoulder_roll.assist_boost=140\"")
    g.add_argument("--assist-boost-accel", type=float, help="提速时加速度峰值上限 °/s²（默认 2000）")
    g.add_argument("--i-free", dest="i_free", action="store_true", default=None,
                   help="参考在动时每帧清固件积分，丢掉的 V_ff 由 PWM_ff 补上（积分不再抵消前馈、不再单向漂）")
    g.add_argument("--no-i-free", dest="i_free", action="store_false")
    g.add_argument("--assist-brake", type=float, help="重力顺着运动方向拉时，阻尼的刹车部分乘它（0~1，1＝不变）；肩滚转试 0～0.3")
    g.add_argument("--dither", type=float, help="区内抖动：参考在动、实测角在 --dither-zone 内时 PWM_ff 每帧换号 ±它（100 Hz）；肩滚转试 200~300")
    g.add_argument("--dither-zone", help="抖动区 \"下,上\"（°，离机械零点），不给＝全程；肩滚转卡涩区 \"3,35\"")
    g.add_argument("--kp-ff", type=float, help="上位机位置项：它×(参考-实际)（°）")
    g.add_argument("--hold-assist", type=float, help="停住时离目标超过它（°）且卡住，按误差方向推到位；0＝关")
    g.add_argument("--fric-map", help="位置相关附加摩擦：\"62:0,72:250,80:150|68:0,70:130,80:140\"（正向表|反向表，角度:PWM）")
    g.add_argument("--reset-i", dest="reset_i", action="store_true", default=None,
                   help="每段移动开始清一次固件速度环积分（V_ff 发哨兵 10000）")
    g.add_argument("--no-reset-i", dest="reset_i", action="store_false")
    p.add_argument("--rate", type=float, default=200.0, help="命令频率 Hz")
    p.add_argument("--max-deg", type=float, default=15.0, help="允许的最大目标角度（安全限）")
    p.add_argument("--other-max-deg", type=float, default=0.0,
                   help="没在动的其他关节偏离参考超过它就中止；0（默认）＝不检查（它们会受重力下沉）")
    p.add_argument("--track-max-deg", type=float, default=8.0)
    p.add_argument("--track-max-joint", help="单个关节的跟踪误差门限，覆盖 --track-max-deg，例如 \"shoulder_pitch=16\""
                   "（肩俯仰往上穿过 +5～+15° 磨损段会落后 10～12°）")
    p.add_argument("--max-speed", type=float, default=150.0, help="关节速度上限 °/s")
    p.add_argument("--stall-sec", type=float, default=1.0)
    p.add_argument("--osc-max", type=int, default=6,
                   help=f"被测/回零关节 {OSC_WINDOW:g} s 内以 >{OSC_MIN_DPS:g}°/s 来回换向这么多次就中止（0 = 不查）")
    p.add_argument("--pose", help="其余关节的保持姿态，例如 \"elbow=45,upper_arm=30\"（这些关节会回零再移过去；辨识重力随姿态的变化用）")
    p.add_argument("--pose-speed", type=float, default=20.0, help="--pose 移过去/移回来的速度 °/s")
    p.add_argument("--seated", action="store_true",
                   help="机器人坐着：--pose 去、回时肩俯仰先抬到 ≥35°，肘/大臂/小臂折着时不放下肩滚转、肩俯仰（前臂不扫过大腿），肩俯仰只在肩滚转 ±30° 内动")
    p.add_argument("--script", help="show：编排文件（JSON），例如 ../shows/wave.json")
    p.add_argument("--set", help="临时改任意关节的补偿参数（不改 host_ff.json），例如 \"shoulder_pitch.hold_assist=0.8,elbow.hold_assist=0.8\"")
    p.add_argument("--no-sync", action="store_true", help="multi：不同步，各关节按自己的速度走（先到的停着等）")
    p.add_argument("--start", type=float, help="steps/points：先以 10°/s 移到这个角度、停 1 s，再开始阶跃/测点")
    p.add_argument("--seconds", type=float, default=60.0, help="hand：手转时长 s")
    p.add_argument("--channel", type=int, default=0)
    p.add_argument("--iface", help="Linux SocketCAN 接口（例如 can0）；不给就用 USB 分析盒（--channel）")
    p.add_argument("--arm", choices=["1", "2", "3", "4", "23", "24"], default="1",
                   help="哪只手臂：2 / 3 / 4 = 第二 / 第三 / 第四只（config/armN/ 的关节表和补偿参数，记录和状态文件在 logs/armN/；"
                        "第三只已烧坏，只能 --fake）；"
                        "24 = 第二只 + 第四只一起（关节名加前缀 a2_ / a4_，记录在 logs/arm24/）；23 只剩假手臂")
    p.add_argument("--joints", type=Path, help="关节表（默认 config/joints.csv；--arm N 时 config/armN/joints.csv）")
    p.add_argument("--yes", action="store_true", help="跳过开始前和回零前的确认")
    p.add_argument("--after-power-cycle", action="store_true", help="上次中止后已断电重启")
    p.add_argument("--fake", action="store_true", help="不接硬件，用假手臂自测")
    p.add_argument("--fake-stick", type=float, default=0.0,
                   help="假手臂加粘滑（°）：离目标不到这么多就不动，超过后追上来再停。只用来自测卡住救援的逻辑（假手臂不看 PWM）")
    return p


def interrupt_on_signals():
    """Linux：SIGTERM / SIGHUP 和 Ctrl+C 一样抛 KeyboardInterrupt（动过就刹车中止）；第一个信号之后全部忽略，刹车不被打断。"""
    if os.name != "posix":
        return
    sigs = [signal.SIGINT, signal.SIGTERM, signal.SIGHUP]

    def handler(signum, frame):
        for s in sigs:
            signal.signal(s, signal.SIG_IGN)
        INTERRUPT_REASON[0] = {signal.SIGTERM: "被停止（SIGTERM）", signal.SIGHUP: "终端断开（SIGHUP）"}.get(signum, "Ctrl+C")
        raise KeyboardInterrupt

    for s in sigs:
        signal.signal(s, handler)


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    interrupt_on_signals()
    code = run(make_parser().parse_args([a.replace("，", ",") for a in sys.argv[1:]]))   # 中文逗号也认
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)    # 读 stdin 的线程可能还卡在 readline 上：直接退出，免得解释器收尾时卡住
