"""随机编排生成器：在各关节的安全范围、好速度区里随机挑目标、速度和时机，生成一段 JSON 编排，
用来检验补偿的泛化性和鲁棒性（每个种子一段没跑过的动作）。生成后先用 show_preview.py 看。

    python show_random.py --seed 1                 # 生成 ../shows/random_1.json（约 25 s）
    python show_random.py --seed 7 --duration 40
    python show_random.py --seed 1 --big           # 大幅度：生成 ../shows/random_big_1.json
    python show_random.py --seed 1 --arm 2         # 第二只手臂：生成 ../shows/arm2_random_1.json（--big 同样可用）
    python show_random.py --seed 1 --arm 3         # 第三只手臂：生成 ../shows/arm3_random_1.json（--big 同样可用）
    python show_random.py --seed 1 --arm 4         # 第四只手臂：生成 ../shows/arm4_random_1.json（--big 同样可用）
    python show_random.py --seed 5 --arm 2 --tempo "1.0,1.5"   # 变速：慢段、快段交替，生成 ../shows/arm2_random_tempo_5.json
    python show_random.py --seed 1 --arm 2 --fast  # 快速联动：每拍 2～4 个关节一起动，生成 ../shows/arm2_random_fast_1.json
    python show_random.py --seed 1 --arm 2 --mix   # 快慢混合：每步速度在整个范围里随机，生成 ../shows/arm2_random_mix_1.json
    python show_random.py --seed 1 --arm 2 --high  # 举过水平（肩俯仰到 120°，--big 到 150°），可和 --big / --fast / --mix 一起用
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_test as at  # noqa: E402

# 关节：(范围, 速度范围 °/s, 加速度, 一步最小行程 °, 回零角)。范围避开已知弱点：肩俯仰 ±25、肘 25～70（离 0° 端远）
JOINTS = {
    "shoulder_roll":  ((-35, 35), (90, 110), 425, 20, 0),
    "shoulder_pitch": ((-25, 25), (65, 85), 250, 25, 0),
    "elbow":          ((25, 70), (80, 95), 350, 25, 10),
    "upper_arm":      ((-35, 35), (70, 100), 500, 20, 0),
    "forearm":        ((-35, 35), (60, 100), 500, 20, 0),
}
# 大幅度（--big）：在各关节单独实测过的范围里放大；肘保持 30～70°，肩俯仰动时肘都不在下端（避免被甩），不停在 72～76° 紧点；
# 大臂摩擦表覆盖 -86.6～+43.4°，所以正方向只到 +38
JOINTS_BIG = {
    "shoulder_roll":  ((-60, 60), (95, 115), 425, 30, 0),
    "shoulder_pitch": ((-30, 30), (65, 85), 250, 25, 0),
    "elbow":          ((30, 70), (80, 95), 350, 25, 10),
    "upper_arm":      ((-65, 38), (80, 110), 500, 30, 0),
    "forearm":        ((-45, 45), (80, 120), 500, 30, 0),
}
# 肩俯仰冲出（磨损段粘滑）会把肘甩起来，肩滚转转得很开或肘在下端时最严重（10-20 random_big_1 两次 330～343°/s 中止）：
# 肩俯仰只在肩滚转（起点和终点）都在 ±ROLL_FOR_PITCH 以内时动、动时肘 ≥ ELBOW_FOR_PITCH；肩滚转要转到 ±ROLL_FOR_PITCH 以外时肩俯仰必须停着
# 肩俯仰久停后第一次起步最吃力（10-20 random_big_1：停 11 s 后从 0° 抬起，落后 12° 后冲出 186°/s 把肘踢振）：
# 停超过 PITCH_IDLE_MAX 秒就优先让它动
ROLL_FOR_PITCH = 40
PITCH_UP_ACCEL = 180    # 肩俯仰往上的步用较小加速度：从静止抬起先要约 1700 才走得动，参考跑得太快会落后 10° 以上再猛冲（10-21 wave）
PITCH_IDLE_MAX = 2.5
ELBOW_FOR_PITCH = 30
UA_ELBOW_UP = -35       # 大臂低于它时肘不往上走（肘的负载反向，一推就冲出去）
TWIST_MAX = 30          # 肩滚转、大臂不同时朝同一方向超过它（这个姿态肘的负载反向，一动就被前馈推冲出去）
WEIGHT = {"shoulder_roll": 2, "shoulder_pitch": 2, "elbow": 2, "upper_arm": 2, "forearm": 1}
# 第二只手臂（角度按 config/arm2：肩俯仰垂下 +90°、水平 0°、往上为负，回零目标 88 = 垂下；肘 0～120°）。
# 肩俯仰到水平以上（负角度）：只测到 −85°（肘伸直、滚转 0°），而且水平以上的角度是暂定比例（可能偏大约 15°），普通到 −30、大幅度到 −60；
# 手臂举过水平时肘往外弯会把前臂往头那边弯，所以肩俯仰在水平以上（起点或终点 < 0）时肘不超过 ELBOW_ABOVE2，肘超过它时肩俯仰不去水平以上；
# 手臂举过水平时肩滚转不超过 ±ROLL_ABOVE2（10-28 big_3：肩俯仰 −31° 时滚转 +3→+55° 一路 8 Hz 一停一冲、肘和肩俯仰跟着抖），肩滚转在它以外时肩俯仰不去水平以上；
# 手臂举过水平时大臂不超过 ±UA_ABOVE2（10-28 big_12：肩俯仰 −38°、滚转 −27°、大臂 +37～+49° 时肘从 11.6° 往上起步，推到 2816 还不动，落后 15° 中止；
# 肩部抬起时大臂只测过 ±35°），大臂在它以外时肩俯仰不去水平以上；
# 肩俯仰不停在静止起步特别吃力的紧段（PITCH_TIGHT2：水平以上 −20～−12°、水平附近 0～+8°）；
# 肩俯仰、肘低于约 60°/s 会一停一冲，所以速度区都放在 60 以上；
# 肘不在 56～66° 往上紧段里停/掉头；肘随机动作不超过 80°（80～110° 留给挥手）
# 2026-10-29 手臂装到身体上、换零位后（config/arm2：垂下为 0，肩俯仰往外抬为正、0～90°；大臂、小臂 ±90°）：
# 肩俯仰不再举过水平（编排到 70 / 78°：往上到 +75° 会停在差 2° 处、从那里往下起步先卡再冲）；肘往上紧段 51～62°（旧 56～66°）；
# 肘一步至少 32°（加速度 400 时峰速 ≥80°/s）；大臂抬前臂的负载不超过 UA_LOAD3（大臂 0° 时肘往前弯，肩部抬起、肘弯着时负载大）
JOINTS2 = {
    "shoulder_roll":  ((-30, 30), (60, 75), 300, 20, 0),
    "shoulder_pitch": ((15, 70), (60, 75), 300, 20, 10),
    "elbow":          ((15, 75), (80, 100), 400, 32, 10),
    "upper_arm":      ((-35, 35), (60, 80), 300, 20, 0),
    "forearm":        ((-50, 50), (60, 100), 300, 25, 0),
}
JOINTS2_BIG = {
    "shoulder_roll":  ((-45, 60), (60, 80), 300, 25, 0),
    "shoulder_pitch": ((15, 78), (60, 80), 300, 25, 10),
    "elbow":          ((10, 80), (80, 100), 400, 32, 10),
    "upper_arm":      ((-50, 50), (60, 90), 300, 25, 0),
    "forearm":        ((-70, 70), (70, 110), 300, 30, 0),
}
ELBOW_TIGHT2 = (51, 62)
PITCH_TIGHT2 = ()
ELBOW_ABOVE2 = 45
ROLL_ABOVE2 = 30
UA_ABOVE2 = 35
ABOVE_GAP2 = 6.0      # 大幅度：肩俯仰超过这么多秒没去水平以上，就先把肩滚转、大臂、肘挑进上面的范围，再让肩俯仰往水平以上走
# 举过水平（--high，第二只手臂换零位后：往外抬为正，水平 +90°）：肩俯仰普通到 PITCH_HIGH2、大幅度到 PITCH_HIGH2_BIG，上面三条规则照用
# （10-28 在换零位前的坐标里测出来，那时 −28～−55° = 现在 120～147°），不停在 PITCH_TIGHT2_HIGH（换零位前的 0～+8°、−20～−12°）；
# 不管普通还是大幅度，肩俯仰超过 ABOVE_GAP2 秒没举过水平就先把别的关节挑进举高时的范围、再让它往上走
ABOVE2 = 90
PITCH_HIGH2, PITCH_HIGH2_BIG = 120, 150
PITCH_TIGHT2_HIGH = ((84, 92), (104, 112))
# 举过水平时肩俯仰速度至少 PITCH_HIGH_VMIN（加速度至少 PITCH_HIGH_ACC，短行程也到得了）：11-02 水平以上单关节往返，往下 40～60°/s 时
# 90～120° 一卡一滑（卡住 9～33%、速度在 0～−80°/s 之间跳），80～120°/s 往下卡住 0～4%
PITCH_HIGH_VMIN, PITCH_HIGH_ACC = 80, 600
# 第二只坐在身体上：手臂垂着（肩俯仰 < PITCH_BODY2）、肘弯着（> ELBOW_BODY2）、往后摆（肩滚转 < ROLL_BODY2）时大臂不往里转到 UA_BODY2 以下——
# 手会顶到大腿 / 髋部（10-29、10-30 六次 random_3 开头肩俯仰 10～14、滚转 −24、肘 72 时大臂往 −27 转，都停在 −7～−15° 推到 −1400～−1800 不动，三次中止；
# 同样垂着、肘弯 63°、滚转 +8° 时大臂到 −23° 没事）
PITCH_BODY2 = 25
ELBOW_BODY2 = 30
ROLL_BODY2 = -10
UA_BODY2 = -5
# 变速编排（--tempo）里滚转门槛放到 +10：11-02 random_3 ×1.3 / ×1.5 两次中止，肩俯仰 15°（往下冲到 9°）、肘 73～76°、
# 滚转 −4°、大臂从 −25° 往外转时手压在大腿上，大臂推不动、肘被顶起 5～9°（×1.0 时没碰到）
ROLL_BODY2_FAST = 10
# 快速联动 / 快慢混合（--fast / --mix）里肩俯仰门槛放到 40：11-02 arm2_random_fast_5 ×0.8 中止，肩俯仰 45→25 往下走到 33° 就推不动、
# 大臂停在 −21°（目标 −28°）、肘 73° 被顶住——手压在大腿上（往下有重力帮忙，正常不会卡）
PITCH_BODY2_FAST = 40
# 快速联动随机（--fast，只有第二只手臂）：11-02 速度极限（小臂 400、大臂 300、肘 260、肩滚转 250、肩俯仰往上约 160°/s 都跑完）
# 之后，速度放在极限的 50～80%、加速度同 arm2_fast_combo；每拍挑 2～4 个关节同时出发、同时到位（快的降速，不低于速度区下限）
JOINTS2_FAST = {
    "shoulder_roll":  ((-30, 30), (110, 160), 1200, 20, 0),
    "shoulder_pitch": ((15, 70), (100, 130), 1000, 20, 10),
    "elbow":          ((15, 75), (150, 200), 1500, 32, 10),
    "upper_arm":      ((-35, 35), (120, 180), 1500, 20, 0),
    "forearm":        ((-50, 50), (150, 250), 2500, 25, 0),
}
JOINTS2_FAST_BIG = {
    "shoulder_roll":  ((-45, 60), (110, 160), 1200, 25, 0),
    "shoulder_pitch": ((15, 75), (100, 130), 1000, 25, 10),
    "elbow":          ((10, 80), (150, 200), 1500, 32, 10),
    "upper_arm":      ((-50, 50), (120, 180), 1500, 25, 0),
    "forearm":        ((-70, 70), (150, 250), 2500, 30, 0),
}
CHORD = (2, 3, 3, 4)  # 每拍一起动的关节数（随机挑）
# 快慢混合（--mix，只有第二只手臂）：角度范围同普通 / 大幅度，每步速度在“不卡顿的最低速～快速联动的最高速”里随机，
# 一拍 1～4 个关节、各走各的速度（不同步）；加速度随速度变：max(慢速加速度, 快速加速度 ×(速度 / 最高速)²)，慢的柔、快的利落
JOINTS2_MIX = {
    "shoulder_roll":  ((-30, 30), (60, 160), 1200, 20, 0),
    "shoulder_pitch": ((15, 70), (60, 130), 1000, 20, 10),
    "elbow":          ((15, 75), (80, 200), 1500, 32, 10),
    "upper_arm":      ((-35, 35), (60, 180), 1500, 20, 0),
    "forearm":        ((-50, 50), (60, 250), 2500, 25, 0),
}
JOINTS2_MIX_BIG = {
    "shoulder_roll":  ((-45, 60), (60, 160), 1200, 25, 0),
    "shoulder_pitch": ((15, 75), (60, 130), 1000, 25, 10),
    "elbow":          ((10, 80), (80, 200), 1500, 32, 10),
    "upper_arm":      ((-50, 50), (60, 180), 1500, 25, 0),
    "forearm":        ((-70, 70), (70, 250), 2500, 30, 0),
}
MIX_ACC_MIN = {"shoulder_roll": 300, "shoulder_pitch": 300, "elbow": 400, "upper_arm": 300, "forearm": 300}
CHORD_MIX = (1, 2, 2, 3, 3, 4)
TEMPO_MAX = 1.6       # 变速倍数上限（肘 100°/s × 1.6 = 160，--max-speed 250 时编排峰速不能超过 200）
# 第三只手臂（角度按 config/arm3，2026-10-29 装到身体上换零位后：垂下为 0，肩俯仰往上为负、水平约 −87°；肘 −2～118°，回零 +8°；
# 大臂、小臂 ±90°，回零 0）。规则同第二只（换成第三只的角度）：
# 肩俯仰在水平以上（< −87°）时肘 ≤ 45、肩滚转 ±30、大臂 ±35；肩俯仰只测到 −142°，普通到 −107、大幅度到 −137，不停在 −125～−115°（加润滑脂后仍会咬一下）；
# 肩俯仰 20°/s 一停一冲、40～60 好，速度放 45～65、加速度 200（单关节都用 100 测）；肘往上 80°/s 以下一停一冲，速度放 80～100；
# 肘往上的紧段 20～27°、41～48°、54～70°（换零位前 22～29、43～50、56～72；停在里面再往上起步要 2500～3200），肘不停在这几段里；
# 肘停了一阵后第一趟最紧（10-29 垂下测试第一次常冲到 160～175°/s 中止），开头先让肘快速走两个来回预热；
# 肘不用 60°/s（10-29 用户：60°/s 冲不过紧段的平台）：平滑加减速 400 时行程 d 的峰速 ≈ √(d·400/2)，一步至少 32° 才到 80°/s；
# 大臂抬前臂的负载 |sin肘·(sinα·sin滚转 − cosα·cos滚转·sin外展)|（换零位前 α = 大臂 + 90°）不超过 UA_LOAD3（10-29 大幅度编排：
# 肩滚转 +47°、大臂 +43° 往回、肘 31→73° 时负载 0.53～0.90，推到 2587 只爬 20～40°/s、落后 15° 中止；普通编排最大 0.65 正常）
# 换零位后肩滚转、大臂、小臂的范围按新零点（自然垂下）左右对称取；大臂在新 0° 附近（旧 +97°）还没单独测过。
JOINTS3 = {
    "shoulder_roll":  ((-30, 30), (60, 75), 300, 20, 0),
    "shoulder_pitch": ((-107, -2), (45, 65), 200, 25, 0),
    "elbow":          ((13, 73), (80, 100), 400, 32, 8),
    "upper_arm":      ((-35, 35), (60, 80), 300, 20, 0),
    "forearm":        ((-50, 50), (60, 100), 300, 25, 0),
}
JOINTS3_BIG = {
    "shoulder_roll":  ((-45, 45), (60, 80), 300, 25, 0),
    "shoulder_pitch": ((-137, -2), (45, 65), 200, 25, 0),
    "elbow":          ((8, 78), (80, 100), 400, 32, 8),
    "upper_arm":      ((-45, 45), (60, 90), 300, 25, 0),
    "forearm":        ((-70, 70), (70, 110), 300, 30, 0),
}
ELBOW_TIGHT3 = ((20, 27), (41, 48), (54, 70))
PITCH_TIGHT3 = ((-125, -115),)
ELBOW_WARMUP3 = ((43, 100), (10, 100), (56, 100), (16, 100))   # (目标, 速度)：开头肘的预热来回（每段 ≥33°，峰速 ≥80°/s）
UA_LOAD3 = 0.7
ABOVE3 = -87          # 肩俯仰小于它＝手臂举过水平（换零位前 −90）
# 第四只手臂（左手，角度约定同第二只：垂下 0、肩俯仰往外抬为正；2026-11-05 量过减速比：肩俯仰 0.921、大臂 1.2754）。范围和速度都在实测过的以内：
# 肩俯仰 20～70°、50～65°/s 跑通，低速一卡一冲；大臂、小臂低速也卡（大臂 49°/s 托举时卡住，约 60～70°/s 好），所以速度下限放高；
# 肘有约 5° 齿轮间隙：负载一换向就跳一下、高速时冲到 185～250°/s，降低前馈也没用（11-05 多关节），所以肘的负载 K 全程不能低于 ELBOW_LOAD4_MIN；
# 大臂托举负载到 0.68 时卡过（PWM 2715），上限比第三只严；贴腿规则用第二只最严的那组（肩俯仰 40、滚转 +10）。
JOINTS4 = {
    "shoulder_roll":  ((-30, 30), (60, 75), 300, 20, 0),
    "shoulder_pitch": ((20, 70), (50, 65), 330, 20, 10),
    "elbow":          ((15, 75), (80, 100), 400, 32, 10),
    "upper_arm":      ((-35, 35), (55, 70), 300, 20, 0),
    "forearm":        ((-50, 50), (70, 100), 300, 25, 0),
}
JOINTS4_BIG = {
    "shoulder_roll":  ((-45, 45), (60, 80), 300, 25, 0),
    "shoulder_pitch": ((20, 70), (50, 65), 330, 25, 10),
    "elbow":          ((15, 75), (80, 100), 400, 32, 10),
    "upper_arm":      ((-45, 45), (55, 70), 300, 25, 0),
    "forearm":        ((-60, 60), (70, 100), 300, 30, 0),
}
UA_LOAD4 = 0.6
ELBOW_LOAD4_MIN = 0.05
KIN_UA_OFFSET4 = 6.6     # config/arm4/host_ff.json 的 kin_ua_offset
# 第四只快速联动（--fast --arm 4）：11-05 速度极限都完整跑完（小臂 250、大臂 200、肘 200、肩俯仰 120（往上实际约 100）、
# 肩滚转 200（肘放在 60°；肘停在 +10° 时 160 那档肘掉到保护线））。速度放在极限的 60～85%。
# 肘负载 K 小时齿轮间隙没被压住，别的关节一加速肘就在间隙里晃 5～8°（11-05 速度极限时肘停在 +10°、K 约 0.15），所以快速时 K 全程 ≥ ELBOW_LOAD4_MIN_FAST
JOINTS4_FAST = {
    "shoulder_roll":  ((-30, 30), (100, 150), 1200, 20, 0),
    "shoulder_pitch": ((20, 70), (75, 95), 700, 20, 10),
    "elbow":          ((15, 75), (130, 170), 1300, 32, 10),
    "upper_arm":      ((-35, 35), (110, 160), 1300, 20, 0),
    "forearm":        ((-50, 50), (150, 210), 1600, 25, 0),
}
JOINTS4_FAST_BIG = {
    "shoulder_roll":  ((-45, 45), (100, 150), 1200, 25, 0),
    "shoulder_pitch": ((20, 70), (75, 95), 700, 25, 10),
    "elbow":          ((15, 75), (130, 170), 1300, 32, 10),
    "upper_arm":      ((-45, 45), (110, 160), 1300, 25, 0),
    "forearm":        ((-60, 60), (150, 210), 1600, 30, 0),
}
ELBOW_LOAD4_MIN_FAST = 0.2
# 第四只肩滚转往前 44° 时肩俯仰从 38° 往上抬，推到 2015 一动不动（11-05 双臂镜像编排三次都在这里中止；第二只同样姿态 1260～1560 就走了；
# 第四只肩俯仰的测试都是肩滚转 ±30° 以内）：肩俯仰只在肩滚转（这步走完前）都在 ±ROLL_FOR_PITCH4 以内时动，肩俯仰在动时肩滚转不出这个范围
ROLL_FOR_PITCH4 = 30


def ua_load3(roll, pitch, elbow, ua, arm="3"):
    """大臂抬前臂的重力系数绝对值（同 config/arm2、arm3/host_ff.json 的 kin_* 参数）。第二只（换零位后）：φ = 肩俯仰 − 2.32、
    α = 大臂 + 11.57°、肘 + 4.56°；第三只（换零位后）：φ = 3.04 − 肩俯仰、α = 大臂 + 187.28°、肘 + 2.10°、滚转 − 14.02°；
    第四只：φ = 肩俯仰、α = 大臂 + KIN_UA_OFFSET4。"""
    if arm == "4":
        e, al, r, ph = (math.radians(x) for x in (elbow, ua + KIN_UA_OFFSET4, roll, pitch))
    elif arm == "2":
        e, al, r, ph = (math.radians(x) for x in (elbow + 4.56, ua + 11.57, roll, pitch - 2.32))
    else:
        e, al, r, ph = (math.radians(x) for x in (elbow + 2.098, ua + 187.284, roll - 14.023, 3.039 - pitch))
    return abs(math.sin(e) * (math.sin(al) * math.sin(r) - math.cos(al) * math.cos(r) * math.sin(ph)))


def elbow_load4(roll, pitch, elbow, ua):
    """第四只肘的重力系数（同 arm_test.FFParams.kin_factor）：> 0 ＝ 前臂把肘往伸直方向拉；过零时肘要走过齿轮间隙。"""
    e, r, ph, u = (math.radians(x) for x in (elbow, roll, pitch, ua + KIN_UA_OFFSET4))
    return (math.sin(e) * math.cos(ph) * math.cos(r)
            + math.cos(e) * (math.cos(u) * math.sin(r) + math.sin(u) * math.sin(ph) * math.cos(r)))


def move_time(d, v, a):
    m = at.Move(0, d, v, a, smooth=True)
    m.start(0.0, {0: 0.0})
    return 2 * m.ta + m.tf


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--duration", type=float, default=25.0)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--big", action="store_true", help="大幅度范围（第一只手臂：肩滚转 ±60、肩俯仰 ±30、大臂 -65～+38、小臂 ±45、肘 30～70；第二只见 JOINTS2_BIG）")
    ap.add_argument("--arm", choices=["1", "2", "3", "4"], default="1", help="2 / 3 / 4 = 第二 / 第三 / 第四只手臂的范围和规则")
    ap.add_argument("--tempo", help="变速：\"慢,快\" 倍数，如 \"1.0,1.5\"。编排分成 2.5～4.5 s 一段，慢段、快段交替，"
                    "快段之后常常全身停 0.4～0.9 s；段里速度 × 倍数、加速度 × 倍数²、步间隔 ÷ 倍数。输出名带 tempo")
    ap.add_argument("--fast", action="store_true",
                    help="快速联动（第二、四只手臂）：每拍 2～4 个关节一起出发、一起到位，速度见 JOINTS2_FAST / JOINTS4_FAST。输出名带 fast")
    ap.add_argument("--high", action="store_true",
                    help="举过水平（只有第二只手臂）：肩俯仰到 120°（--big 150°），举高时肘 ≤ 45、肩滚转 ±30、大臂 ±35。输出名带 high")
    ap.add_argument("--mirror", action="store_true",
                    help="只给第四只：编排同时满足第二只的规则（肘不停在 51～62° 紧段、第二只的大臂负载），两只手臂跑同一个编排＝镜像动作。输出名带 mirror")
    ap.add_argument("--mix", action="store_true",
                    help="快慢混合（只有第二只手臂）：每步速度在整个范围里随机、一拍 1～4 个关节各走各的，速度见 JOINTS2_MIX。输出名带 mix")
    a = ap.parse_args()
    if (a.fast and a.arm not in ("2", "4")) or (a.mix and a.arm != "2") or ((a.fast or a.mix) and (a.tempo or (a.fast and a.mix))):
        raise SystemExit("--fast 只有第二、四只手臂、--mix 只有第二只（测过速度极限），不和 --tempo 一起用，两个也不能一起用")
    if a.mirror and a.arm != "4":
        raise SystemExit("--mirror 只给第四只（生成第二、四只都能跑的镜像编排）")
    if a.high and a.arm != "2":
        raise SystemExit("--high 只有第二只手臂（换零位后往外抬为正、水平 +90°）")
    tempo = [float(x) for x in a.tempo.replace("，", ",").split(",")] if a.tempo else None
    if tempo and not (len(tempo) == 2 and 1.0 <= tempo[0] <= tempo[1] <= TEMPO_MAX):
        raise SystemExit(f"--tempo 写成 \"慢,快\"，1.0 ≤ 慢 ≤ 快 ≤ {TEMPO_MAX:g}（速度区下限已经是不卡顿的最低速，不能再慢）")
    arm4 = a.arm == "4"
    roll_body = ROLL_BODY2_FAST if (tempo or a.fast or a.mix or a.high or arm4) else ROLL_BODY2
    pitch_body = PITCH_BODY2_FAST if (a.fast or a.mix or a.high or arm4) else PITCH_BODY2
    ua_limit = UA_LOAD4 if arm4 else UA_LOAD3
    global JOINTS
    arm3 = a.arm == "3"
    arm2 = a.arm in ("2", "3", "4")         # 第三、四只用第二只的那套规则（角度、范围换成各自的）
    above = ABOVE3 if arm3 else -1e9 if arm2 else 0   # 肩俯仰小于它＝手臂举过水平（第二只换零位后到不了水平以上）
    up = -1                                # 肩俯仰往上抬的方向：第一、三只往上为负
    if a.high:                             # 第二只（换零位后）往外抬为正，大于 ABOVE2 ＝ 举过水平
        above, up = ABOVE2, 1
        pitch_tight = PITCH_TIGHT2_HIGH

    def ab(x):
        """> 0 ＝ 肩俯仰在水平以上。"""
        return up * (x - above)
    elbow_tight = ELBOW_TIGHT3 if arm3 else () if (arm4 and not a.mirror) else (ELBOW_TIGHT2,)
    pitch_tight = PITCH_TIGHT3 if arm3 else PITCH_TIGHT2
    if arm3:
        JOINTS = JOINTS3_BIG if a.big else JOINTS3
    elif arm4 and a.fast:
        JOINTS = JOINTS4_FAST_BIG if a.big else JOINTS4_FAST
    elif arm4:
        JOINTS = JOINTS4_BIG if a.big else JOINTS4
    elif arm2 and a.fast:
        JOINTS = JOINTS2_FAST_BIG if a.big else JOINTS2_FAST
    elif arm2 and a.mix:
        JOINTS = JOINTS2_MIX_BIG if a.big else JOINTS2_MIX
    elif arm2:
        JOINTS = JOINTS2_BIG if a.big else JOINTS2
    elif a.big:
        JOINTS = JOINTS_BIG
    if a.high:
        (plo, _), (pvlo, pvhi), pacc, *rest = JOINTS["shoulder_pitch"]
        JOINTS = {**JOINTS, "shoulder_pitch": ((plo, PITCH_HIGH2_BIG if a.big else PITCH_HIGH2),
                                               (max(pvlo, PITCH_HIGH_VMIN), max(pvhi, PITCH_HIGH_VMIN + 20)),
                                               max(pacc, PITCH_HIGH_ACC), *rest)}
        if a.mix:
            MIX_ACC_MIN["shoulder_pitch"] = max(MIX_ACC_MIN["shoulder_pitch"], PITCH_HIGH_ACC)
    if a.arm == "2" or (arm4 and a.mirror):   # 第二只大臂往里转到读数 −30° 顶住（11-06，joints.csv 下限 −30）：目标不低于 下限 + 10°
        ua_j = {j.name: j for j in at.proto.load_joints(HERE.parent / "config" / "arm2" / "joints.csv")}["upper_arm"]
        ua_lo = math.ceil(ua_j.min_deg + at.LIMIT_MARGIN_DEG)
        (ulo, uhi), *rest = JOINTS["upper_arm"]
        if ulo < ua_lo:
            JOINTS = {**JOINTS, "upper_arm": ((ua_lo, uhi), *rest)}
    rnd = random.Random(a.seed)
    cur = {n: (j[4] if n != "elbow" or arm3 else 10) for n, j in JOINTS.items()}   # 第三只的肘回零 +8°
    prev = dict(cur)                       # 当前这步的起点（这步走完前，关节在 prev～cur 之间）
    busy = {n: 0.0 for n in JOINTS}
    elbow_min = min(ELBOW_FOR_PITCH, JOINTS["elbow"][0][0])
    steps, t = [], 0.3
    last_above = 0.0                       # 肩俯仰上一次到水平以上的时刻（第二只手臂大幅度用）
    # 先把肘弯到范围内（离开 10° 端），其余关节从零位开始
    if arm3:                               # 第三只：肘先快速走两个来回预热（停了一阵后第一趟最紧）
        te = 0.0
        for k, (to, v) in enumerate(ELBOW_WARMUP3):
            steps.append({"at": round(te, 2), "joint": "elbow", "to": to, "speed": v, **({"note": "开始：肘预热"} if k == 0 else {})})
            te += move_time(abs(to - cur["elbow"]), v, JOINTS["elbow"][2]) + 0.05
            prev["elbow"], cur["elbow"] = cur["elbow"], to
        busy["elbow"] = te
        t = te + 0.2
    else:
        e0 = 70 if arm2 else 45              # 第二只：肘一步至少 32°，从 45° 在 15～75° 里走不出去，先到 70°（紧段 51～62° 以上）
        v0, a0 = (JOINTS["elbow"][1][0], JOINTS["elbow"][2]) if (a.fast or a.mix) else (90, 350)
        steps.append({"at": 0.0, "joint": "elbow", "to": e0, "speed": v0, "note": "开始"})
        cur["elbow"] = e0
        busy["elbow"] = move_time(e0 - 10, v0, a0)

    def p_never_above():
        """肩俯仰这步走完前都不在水平以上。"""
        p0, p1 = (prev["shoulder_pitch"], cur["shoulder_pitch"]) if busy["shoulder_pitch"] > t else (cur["shoulder_pitch"],) * 2
        return max(ab(p0), ab(p1)) <= 0

    def narrow(n, lo, hi):
        """肩俯仰超过 ABOVE_GAP2 秒没举过水平：先把肩滚转、大臂、肘挑进举高时的范围，肩俯仰挑水平以上的目标。"""
        if not (arm2 and (a.big or a.high) and above > -1e8 and t - last_above > ABOVE_GAP2):
            return lo, hi
        if n == "shoulder_roll":
            return max(lo, -ROLL_ABOVE2), min(hi, ROLL_ABOVE2)
        if n == "upper_arm":
            return max(lo, -UA_ABOVE2), min(hi, UA_ABOVE2)
        if n == "elbow":
            return lo, min(hi, ELBOW_ABOVE2)
        if n == "shoulder_pitch":
            return (lo, min(hi, above - 5)) if up < 0 else (max(lo, above + 5), hi)
        return lo, hi

    def allowed(n, to):
        if arm2:                             # 第二只手臂：避开紧段（停在里面再起步要很大推力）；手臂举过水平时肘不大弯
            def lo_of(o):                    # 关节这步走完前的最小 / 最大角
                return min(cur[o], prev[o]) if busy[o] > t else cur[o]

            def hi_of(o):
                return max(cur[o], prev[o]) if busy[o] > t else cur[o]
            if n in ("shoulder_roll", "shoulder_pitch", "elbow", "upper_arm"):
                # 这步走完前四个关节各自可能在的范围（这步的关节 = 当前～目标），取三点网格上的最大负载
                rng = {o: ((min(cur[o], to), max(cur[o], to)) if o == n else (lo_of(o), hi_of(o)))
                       for o in ("shoulder_roll", "shoulder_pitch", "elbow", "upper_arm")}
                pts = {o: (a0, (a0 + a1) / 2, a1) for o, (a0, a1) in rng.items()}
                if max(ua_load3(r, p, e, u, a.arm) for r in pts["shoulder_roll"] for p in pts["shoulder_pitch"]
                       for e in pts["elbow"] for u in pts["upper_arm"]) > ua_limit:
                    return False
                if arm4 and min(elbow_load4(r, p, e, u) for r in pts["shoulder_roll"] for p in pts["shoulder_pitch"]
                                for e in pts["elbow"] for u in pts["upper_arm"]) < (ELBOW_LOAD4_MIN_FAST if a.fast else ELBOW_LOAD4_MIN):
                    return False
                if a.mirror and max(ua_load3(r, p, e, u, "2") for r in pts["shoulder_roll"] for p in pts["shoulder_pitch"]
                                    for e in pts["elbow"] for u in pts["upper_arm"]) > UA_LOAD3:
                    return False
                if (a.arm in ("2", "4") and rng["shoulder_pitch"][0] < pitch_body and rng["elbow"][1] > ELBOW_BODY2
                        and rng["shoulder_roll"][0] < roll_body and rng["upper_arm"][0] < UA_BODY2):
                    return False
            if arm4 and n == "shoulder_pitch" and max(abs(lo_of("shoulder_roll")), abs(hi_of("shoulder_roll"))) > ROLL_FOR_PITCH4:
                return False
            if arm4 and n == "shoulder_roll" and abs(to) > ROLL_FOR_PITCH4 and busy["shoulder_pitch"] > t:
                return False
            if n == "elbow":
                if any(lo <= to <= hi for lo, hi in elbow_tight):
                    return False
                return to <= ELBOW_ABOVE2 or p_never_above()
            if n in ("shoulder_roll", "upper_arm"):
                lim = ROLL_ABOVE2 if n == "shoulder_roll" else UA_ABOVE2
                return abs(to) <= lim or p_never_above()
            if n == "shoulder_pitch":
                if any(lo <= to <= hi for lo, hi in pitch_tight):
                    return False
                return ab(to) <= 0 or (hi_of("elbow") <= ELBOW_ABOVE2
                                   and max(abs(lo_of("shoulder_roll")), abs(hi_of("shoulder_roll"))) <= ROLL_ABOVE2
                                   and max(abs(lo_of("upper_arm")), abs(hi_of("upper_arm"))) <= UA_ABOVE2)
            return True
        if n == "shoulder_pitch":
            roll_ok = abs(cur["shoulder_roll"]) <= ROLL_FOR_PITCH and (
                busy["shoulder_roll"] <= t or abs(prev["shoulder_roll"]) <= ROLL_FOR_PITCH)
            elbow_ok = min(cur["elbow"], prev["elbow"] if busy["elbow"] > t else cur["elbow"]) >= elbow_min
            return roll_ok and elbow_ok
        if n in ("shoulder_roll", "upper_arm"):
            other = "upper_arm" if n == "shoulder_roll" else "shoulder_roll"
            for o in (cur[other], prev[other] if busy[other] > t else cur[other]):
                if to * o > 0 and min(abs(to), abs(o)) > TWIST_MAX:
                    return False
        if n == "shoulder_roll" and abs(to) > ROLL_FOR_PITCH:
            return busy["shoulder_pitch"] <= t
        if n == "elbow" and to > cur["elbow"]:
            if min(cur["upper_arm"], prev["upper_arm"] if busy["upper_arm"] > t else cur["upper_arm"]) < UA_ELBOW_UP:
                return False
        if n == "upper_arm" and to < UA_ELBOW_UP and busy["elbow"] > t and cur["elbow"] > prev["elbow"]:
            return False
        if n == "elbow" and to < elbow_min:
            return busy["shoulder_pitch"] <= t
        return True
    def pick_weights(pool):
        return [WEIGHT[x] * (6 if x == "shoulder_pitch" and t - busy[x] > PITCH_IDLE_MAX else 1) for x in pool]

    def sync_speed(d, T, acc, vlo, v):
        """让行程 d 正好用 T 秒走完的速度（在 vlo～v 之间；vlo 也走得比 T 快就用 vlo）。"""
        if move_time(d, vlo, acc) <= T:
            return vlo
        lo_v, hi_v = vlo, v
        for _ in range(30):
            mid = (lo_v + hi_v) / 2
            lo_v, hi_v = (mid, hi_v) if move_time(d, mid, acc) > T else (lo_v, mid)
        return round(hi_v)

    def mix_accel(n, v):
        return max(MIX_ACC_MIN[n], round(JOINTS[n][2] * (v / JOINTS[n][1][1]) ** 2, -1))
    while (a.fast or a.mix) and t < a.duration:   # 每拍几个关节一起出发（--fast 一起到位）；空出来的关节马上接下一拍
        free = [n for n in JOINTS if busy[n] <= t]
        if len(free) < (1 if a.mix else 2):
            t = sorted(busy.values())[0 if a.mix else 1] + 0.02
            continue
        size, pool, chord = min(len(free), rnd.choice(CHORD_MIX if a.mix else CHORD)), list(free), []
        while pool and len(chord) < size:
            n = rnd.choices(pool, weights=pick_weights(pool))[0]
            pool.remove(n)
            (lo, hi), (vlo, vhi), acc, dmin, _ = JOINTS[n]
            lo, hi = narrow(n, lo, hi)
            for _ in range(50):
                to = rnd.randint(lo, hi)
                if abs(to - cur[n]) >= dmin and allowed(n, to):
                    break
            else:
                continue
            v = rnd.randint(vlo, vhi)
            if a.mix:
                acc = mix_accel(n, v)
            busy[n] = t + move_time(abs(to - cur[n]), v, acc)   # 先占上：后挑的关节按它在动查规则
            prev[n], cur[n] = cur[n], to
            chord.append((n, v))
            if a.mix:
                steps.append({"at": round(t, 2), "joint": n, "to": to, "speed": v, "accel": acc})
        if not chord:
            t += 0.2
            continue
        if a.mix:                         # 快慢混合：各走各的速度，不同步
            last_above = max([last_above] + [busy[n] for n, _ in chord if n == "shoulder_pitch" and ab(cur[n]) > 0])
            t += rnd.uniform(0.05, 0.5)
            continue
        T = max(busy[n] for n, _ in chord) - t
        for n, v in chord:
            (_, _), (vlo, _), acc, _, _ = JOINTS[n]
            d = abs(cur[n] - prev[n])
            v = sync_speed(d, T, acc, vlo, v)
            busy[n] = t + move_time(d, v, acc)
            steps.append({"at": round(t, 2), "joint": n, "to": cur[n], "speed": v,
                          **({"note": f"{len(chord)} 个关节一起"} if len(chord) >= 4 else {})})
        last_above = max([last_above] + [busy[n] for n, _ in chord if n == "shoulder_pitch" and ab(cur[n]) > 0])
        t += rnd.uniform(0.05, 0.3)
    k, phrase_end, fast, phrase_note = 1.0, 0.0, True, None   # 变速：这段的倍数、到几秒、是不是快段、段首注释
    while not a.fast and t < a.duration:
        if tempo and t >= phrase_end:
            if fast and phrase_end > 0 and rnd.random() < 0.6:   # 快段结束：常常等所有关节走完、全身停一下再慢下来
                t = max(t, max(busy.values())) + rnd.uniform(0.4, 0.9)
            fast = not fast
            k = rnd.uniform(max(tempo[0], tempo[1] - 0.1), tempo[1]) if fast else rnd.uniform(tempo[0], min(tempo[1], tempo[0] + 0.1))
            phrase_end = t + rnd.uniform(2.5, 4.5)
            phrase_note = f"{'快' if fast else '慢'}段 ×{k:.2f}"
        free = [n for n in JOINTS if busy[n] <= t]
        if not free:
            t = min(busy.values()) + 0.05
            continue
        n = rnd.choices(free, weights=[WEIGHT[x] * (6 if x == "shoulder_pitch" and t - busy[x] > PITCH_IDLE_MAX else 1)
                                       for x in free])[0]
        (lo, hi), (vlo, vhi), acc, dmin, _ = JOINTS[n]
        # 肩俯仰等太久、又被肩滚转（在 ±ROLL_FOR_PITCH 以外）挡着：先让肩滚转回到范围内
        if (not arm2 and t - busy["shoulder_pitch"] > PITCH_IDLE_MAX and abs(cur["shoulder_roll"]) > ROLL_FOR_PITCH
                and "shoulder_roll" in free):
            n = "shoulder_roll"
            (lo, hi), (vlo, vhi), acc, dmin, _ = JOINTS[n]
            lo, hi = max(lo, -ROLL_FOR_PITCH), min(hi, ROLL_FOR_PITCH)
        lo, hi = narrow(n, lo, hi)
        for _ in range(50):
            to = rnd.randint(lo, hi)
            if abs(to - cur[n]) >= dmin and allowed(n, to):
                break
        else:
            t += 0.2
            continue
        v = rnd.randint(vlo, vhi)
        step = {"at": round(t, 2), "joint": n, "to": to, "speed": v}
        if n == "shoulder_pitch" and to > cur[n] and not arm2:
            acc = PITCH_UP_ACCEL
            step["accel"] = acc
        if tempo:
            step["speed"] = v = round(v * k)
            step["accel"] = acc = round(acc * k * k)
            if phrase_note:
                step["note"], phrase_note = phrase_note, None
        steps.append(step)
        busy[n] = t + move_time(abs(to - cur[n]), v, acc)
        if n == "shoulder_pitch" and ab(to) > 0:
            last_above = busy[n]
        prev[n], cur[n] = cur[n], to
        t += rnd.uniform(0.15, 0.6) / k
    # 回零：肩滚转、大臂、小臂先回；肩俯仰等肩滚转回到中间再回；肘最后，等肩俯仰停稳（肘在下端时肩俯仰别动）
    # 快速联动、快慢混合（第二只手臂）：先伸直肘、回正小臂，再回肩滚转、大臂，最后放下肩俯仰——肘伸直后大臂负载小、手碰不到大腿
    # （上面那种顺序在肩俯仰抬着、肘弯着时先转肩滚转、大臂，负载会超；大臂差几度没回、肩俯仰放下时手会贴到大腿）
    note = {"note": "回零"}
    t = max(max(busy.values()), t) + (0.1 if (a.fast or a.mix) else 0.3)
    for group in ((("elbow", "forearm"), ("shoulder_roll", "upper_arm"), ("shoulder_pitch",)) if (a.fast or a.mix) else ()):
        t_g = t
        for n in group:
            if abs(cur[n] - JOINTS[n][4]) > 1:
                v = (JOINTS[n][1][0] + JOINTS[n][1][1]) // 2
                acc = mix_accel(n, v)
                steps.append({"at": round(t, 2), "joint": n, "to": JOINTS[n][4], "speed": v, "accel": acc, **note})
                note = {}
                t_g = max(t_g, t + move_time(abs(cur[n] - JOINTS[n][4]), v, acc))
                cur[n] = JOINTS[n][4]
        t = t_g + 0.05
    t_end = {}
    for k, n in enumerate(["shoulder_roll", "upper_arm", "forearm"]):
        home = JOINTS[n][4]
        t_end[n] = t
        if abs(cur[n] - home) > 8:          # 差得很少的留给 arm_test 结束时统一回零
            v = JOINTS[n][1][1]
            steps.append({"at": round(t + 0.25 * k, 2), "joint": n, "to": home, "speed": v, **note})
            note = {}
            t_end[n] = t + 0.25 * k + move_time(abs(cur[n] - home), v, JOINTS[n][2])
    tp = max(t + 0.75, t_end["shoulder_roll"])
    t_end["shoulder_pitch"] = tp
    ph = JOINTS["shoulder_pitch"][4]
    if abs(cur["shoulder_pitch"] - ph) > 8:
        v = JOINTS["shoulder_pitch"][1][1]
        steps.append({"at": round(tp, 2), "joint": "shoulder_pitch", "to": ph, "speed": v, **note})
        t_end["shoulder_pitch"] = tp + move_time(abs(cur["shoulder_pitch"] - ph), v, JOINTS["shoulder_pitch"][2])
    if abs(cur["elbow"] - JOINTS["elbow"][4]) > 8:
        steps.append({"at": round(max(tp + 0.25, t_end["shoulder_pitch"] + 0.3), 2), "joint": "elbow",
                      "to": JOINTS["elbow"][4], "speed": JOINTS["elbow"][1][1]})
    who = "第四只手臂" if arm4 else "第三只手臂" if arm3 else "第二只手臂" if arm2 else ""
    data = {"title": f"{who}随机编排{'（大幅度）' if a.big else ''}{f'（变速 ×{tempo[0]:g}～{tempo[1]:g}）' if tempo else ''}{'（快速联动）' if a.fast else ''}{'（快慢混合）' if a.mix else ''}{'（举过水平）' if a.high else ''} {a.seed}",
            "说明": "show_random.py 生成；用 show_preview.py 预览，arm_test.py show 运行。"
                    + ("第四只手臂：加 --arm 4。" if arm4 else "第三只手臂：加 --arm 3。" if arm3 else "第二只手臂：加 --arm 2（2026-10-29 换零位后的坐标）。" if arm2 else ""),
            "accel": {n: j[2] for n, j in JOINTS.items()}, "steps": steps}
    out = a.out or HERE.parent / "shows" / f"{'arm4_' if arm4 else 'arm3_' if arm3 else 'arm2_' if arm2 else ''}random_{'big_' if a.big else ''}{'tempo_' if tempo else ''}{'fast_' if a.fast else ''}{'mix_' if a.mix else ''}{'high_' if a.high else ''}{'mirror_' if a.mirror else ''}{a.seed}.json"
    out.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{out}：{len(steps)} 步")
    if a.arm in ("2", "4"):
        check_arm2(out, roll_body, pitch_body, a.arm, k_warn=0.1 if a.fast else 0.0)
    if a.mirror:                          # 第二只照同一个编排跑：按第二只的规则再查一遍
        check_arm2(out, ROLL_BODY2_FAST, PITCH_BODY2_FAST, "2")


def check_arm2(path, roll_body, pitch_body, arm="2", k_warn=0.0):
    """按 arm_test.py 实际的时间表（到时间且关节空闲才走）采样整段，含收尾回零，再查一遍大臂负载和贴腿规则；第四只再查肘的负载。"""
    joints = at.proto.load_joints(HERE.parent / "config" / f"arm{arm}" / "joints.csv")
    ua_limit = UA_LOAD4 if arm == "4" else UA_LOAD3
    k_min = (9.0, 0.0)
    title, steps = at.load_show(path, joints, 400.0)
    home = {j.name: at.home_deg(j) for j in joints}
    plan = at.plan_show(steps, home)
    tl = at.Timeline(steps, title)
    refs = {j.reply_id: home[j.name] for j in joints}
    tl.start(0.0, refs)
    t, T, load, body, high = 0.0, max(t1 for _, t1, _, _ in plan), (0.0, 0.0), 0.0, 0.0
    roll_pitch, p_last = 0.0, None        # 第四只：肩俯仰在动（参考 > 5°/s）时肩滚转超出 ±ROLL_FOR_PITCH4 的时间
    while t <= T:
        out, _ = tl.sample(t, refs)
        q = {j.name: out.get(j.reply_id, (refs[j.reply_id], 0.0))[0] for j in joints}
        if arm == "4" and p_last is not None and abs(q["shoulder_pitch"] - p_last) > 0.05 and abs(q["shoulder_roll"]) > ROLL_FOR_PITCH4 + 1:
            roll_pitch += 0.01
        p_last = q["shoulder_pitch"]
        ld = ua_load3(q["shoulder_roll"], q["shoulder_pitch"], q["elbow"], q["upper_arm"], arm)
        load = max(load, (ld, t))
        if arm == "4":
            k_min = min(k_min, (elbow_load4(q["shoulder_roll"], q["shoulder_pitch"], q["elbow"], q["upper_arm"]), t))
        if (q["shoulder_pitch"] < pitch_body and q["elbow"] > ELBOW_BODY2 and q["shoulder_roll"] < roll_body
                and q["upper_arm"] < UA_BODY2):
            body += 0.01
        if q["shoulder_pitch"] > ABOVE2 and (q["elbow"] > ELBOW_ABOVE2 + 2 or abs(q["shoulder_roll"]) > ROLL_ABOVE2 + 2
                                             or abs(q["upper_arm"]) > UA_ABOVE2 + 2):
            high += 0.01
        t += 0.01
    if arm == "4":
        print(f"按实际时间表复查：大臂负载最大 {load[0]:.2f}（{load[1]:.1f} s）、肘负载最小 {k_min[0]:+.2f}（{k_min[1]:.1f} s）、贴腿姿势 {body:.2f} s、"
              f"肩俯仰在动时肩滚转超出 ±{ROLL_FOR_PITCH4} {roll_pitch:.2f} s")
    if load[0] > ua_limit + 0.02 or body > 0 or high > 0 or (arm == "4" and (k_min[0] < k_warn or roll_pitch > 0)):
        print(f"!!! 按实际时间表复查：大臂负载最大 {load[0]:.2f}（{load[1]:.1f} s，上限 {ua_limit:g}）、贴腿姿势 {body:.2f} s、"
              f"举过水平时超范围 {high:.2f} s" + (f"、肘负载最小 {k_min[0]:+.2f}" if arm == "4" else "") + "——换个种子")


if __name__ == "__main__":
    main()
