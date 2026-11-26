"""关节角轨迹 CSV（URDF 关节名 L_/R_shoulder_pitch…，角度°，相对机械零点）→ 实机编排（arm_test.py show）。

    python csv_to_show.py <轨迹.csv>                          # 默认 30 帧/s
    python csv_to_show.py <轨迹.csv> --fps 60 --name checking_time

CSV 格式：第一列 Frame，后面 L_/R_ × shoulder_pitch、shoulder_roll、shoulder_yaw、elbow、forearm_roll，单位度。
角度是相对机械零点的（手臂自然垂下 = 全 0），所以 实机角度 = 符号 × CSV 值（同 show_sim.py 的 MAP）：
    肩滚转（+ 往前）= −X_shoulder_pitch    肩俯仰（+ 往外）= +X_shoulder_roll    大臂（+ 往外转）= −X_shoulder_yaw
    肘（+ 弯）      = +X_elbow             小臂（+ 往外转）= −X_forearm_roll
右手 R = 第二只手臂（a2_），左手 L = 第四只手臂（a4_）。

做法：
1. 换成实机角度，超出实机允许范围（joints.csv 限位各留 10°）的帧夹到边上（打印出来）；
2. 整段几乎不动的关节（范围 < --min-range）不出步，停在回零位置；
3. 每个关节按 Ramer–Douglas–Peucker 取关键帧（误差 ≤ --tol），同方向的相邻段并成一步（arm_test 每步从停到停，
   拆成几段会一走一停），小于 --min-step 的来回当停住；每步的速度按“在这一段的时间里走完”算（梯形加减速），
   低于 --floor 的提到下限（慢了容易一卡一冲：提前到、停着等下一步）；
4. 开头留 --lead 秒从回零位置走到第一帧的姿势。
输出 shows/sim/<名>.json（两只手臂格式，show_sim.py --arm 24 预览、查外壳间距）；只有一只手臂在动时，
另存单只手臂的 shows/arm<N>_<名>.json（arm_test.py show --arm N），并按那只手臂的规则复查（大臂负载、肘负载、贴腿）。
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import io
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "win"))
import arm_protocol as proto  # noqa: E402
import arm_test as at  # noqa: E402

SHOWS = HERE.parent / "shows"
CFG = HERE.parent / "config"
MAP = {                                               # 实机关节 → (CSV 关节后缀, 符号)，同 show_sim.py
    "shoulder_roll": ("shoulder_pitch", -1.0),
    "shoulder_pitch": ("shoulder_roll", +1.0),
    "upper_arm": ("shoulder_yaw", -1.0),
    "elbow": ("elbow", +1.0),
    "forearm": ("forearm_roll", -1.0),
}
ARM_OF = {"R": "2", "L": "4"}
LABEL = {"shoulder_roll": "肩滚转", "shoulder_pitch": "肩俯仰", "upper_arm": "大臂", "elbow": "肘", "forearm": "小臂"}
SIDE_LABEL = {"R": "右手（第二只）", "L": "左手（第四只）"}
FLOOR = {"shoulder_roll": 40, "shoulder_pitch": 45, "elbow": 50, "upper_arm": 45, "forearm": 50}    # °/s，再慢容易一卡一冲
# 速度上限、加速度 = 快速随机编排（show_random --fast）实机跑通过的最大值，按手臂分
CAP = {"4": {"shoulder_roll": 150, "shoulder_pitch": 95, "elbow": 170, "upper_arm": 160, "forearm": 210},
       "2": {"shoulder_roll": 160, "shoulder_pitch": 130, "elbow": 200, "upper_arm": 180, "forearm": 250}}
ACCEL = {"4": {"shoulder_roll": 1200, "shoulder_pitch": 700, "elbow": 1300, "upper_arm": 1300, "forearm": 1600},
         "2": {"shoulder_roll": 1200, "shoulder_pitch": 1000, "elbow": 1500, "upper_arm": 1500, "forearm": 2500}}


def rdp(t, y, tol):
    """Ramer–Douglas–Peucker：保留的帧号（含两端）。"""
    keep = {0, len(y) - 1}
    stack = [(0, len(y) - 1)]
    while stack:
        i, k = stack.pop()
        if k - i < 2:
            continue
        best, idx = 0.0, None
        for m in range(i + 1, k):
            yl = y[i] + (y[k] - y[i]) * (t[m] - t[i]) / (t[k] - t[i])
            if abs(y[m] - yl) > best:
                best, idx = abs(y[m] - yl), m
        if best > tol:
            keep.add(idx)
            stack += [(i, idx), (idx, k)]
    return sorted(keep)


def unflip(p, y, r, thr=15.0, zone=70.0):
    """手臂侧平举接近水平（X_shoulder_roll > zone）时 X_shoulder_pitch 和 X_shoulder_yaw 几乎同轴，重定向在两个等价解之间
    一帧跳 100° 以上（两者之和不变）。把每段“接近水平”里的跳变摊开：段内先去掉跳变，再用余弦把差值在整段里慢慢补回，
    两者之和保持原样，段外不变。返回 (p, y, [(起, 止, 补回的度数)])。"""
    n = len(p)
    p, y = list(p), list(y)
    S = [a + b for a, b in zip(p, y)]
    jumps = {k for k in range(n - 1) if abs(p[k + 1] - p[k]) > thr and abs(y[k + 1] - y[k]) > thr
             and abs(S[k + 1] - S[k]) < 5.0}
    eps = []
    for k in sorted(jumps):
        a0, b0 = k, k + 1
        while a0 > 0 and r[a0 - 1] > zone:
            a0 -= 1
        while b0 < n - 1 and r[b0 + 1] > zone:
            b0 += 1
        if eps and a0 <= eps[-1][1]:
            eps[-1] = (eps[-1][0], max(b0, eps[-1][1]))
        else:
            eps.append((a0, b0))
    out = []
    for a0, b0 in eps:
        off, pu = 0.0, [p[a0]]
        for k in range(a0, b0):
            if k in jumps:
                off += p[k + 1] - p[k]
            pu.append(p[k + 1] - off)
        L = max(1, b0 - a0)
        for i, k in enumerate(range(a0, b0 + 1)):
            w = 0.5 - 0.5 * math.cos(math.pi * i / L)
            p[k] = pu[i] + off * w
            y[k] = S[k] - p[k]
        out.append((a0, b0, off))
    return p, y, out


def delay_pitch(steps, accel, lim, rounds=8):
    """第四只：按 arm_test 的时间表（到时间且关节空闲才走）复查，肩俯仰哪一步动的时候肩滚转在 ±lim 外，
    就把这一步推迟到肩滚转回到 ±lim 以内、并且这一步走完前都不出去为止。返回推迟的步数。"""
    joints = proto.load_arms({x: CFG / f"arm{x}" / "joints.csv" for x in ("2", "4")})
    by = {j.name: j for j in joints}
    if "a4_shoulder_pitch" not in by or not any(st["joint"] == "a4_shoulder_pitch" for st in steps):
        return 0
    moved = 0
    for _ in range(rounds):
        data = {"accel": accel, "steps": steps}
        tmp = SHOWS / "sim" / "_delay_pitch_tmp.json"
        tmp.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
        title, ss = at.load_show(tmp, joints, 400.0)
        tmp.unlink()
        home = {j.name: at.home_deg(j) for j in joints}
        tl = at.Timeline(ss, title)
        refs = {j.reply_id: home[j.name] for j in joints}
        tl.start(0.0, refs)
        rr, T, t = by["a4_shoulder_roll"].reply_id, [], 0.0
        roll = []
        while t < max(st["at"] for st in steps) + 6.0:
            out, done = tl.sample(t, refs)
            T.append(t); roll.append(out.get(rr, (tl.cur[rr], 0.0))[0])
            t += 0.01
        bad = None
        for t0, st in tl.log:
            if st.joint.name != "a4_shoulder_pitch":
                continue
            dur = abs(st.to - (st.to if False else 0)) * 0       # 占位
            i0 = int(round(t0 / 0.01))
            # 这一步大约走多久：距离 / 速度 + 速度 / 加速度
            k = next((i for i, (tt, s2) in enumerate(tl.log) if s2 is st), None)
            prev = home["a4_shoulder_pitch"]
            for tt, s2 in tl.log:
                if s2 is st:
                    break
                if s2.joint.name == "a4_shoulder_pitch":
                    prev = s2.to
            d = abs(st.to - prev)
            n = int(round((d / st.speed + st.speed / st.accel) / 0.01)) + 5
            if any(abs(x) > lim + 0.5 for x in roll[i0:i0 + n]):
                j = i0
                while j < len(roll) and any(abs(x) > lim + 0.5 for x in roll[j:j + n]):
                    j += 1
                bad = (st, T[min(j, len(T) - 1)])
                break
        if bad is None:
            return moved
        st, t_new = bad
        for d0 in steps:
            if d0["joint"] == "a4_shoulder_pitch" and abs(d0["to"] - st.to) < 0.05 and abs(d0["at"] - st.at) < 0.005:
                d0["at"] = round(t_new + 0.02, 2)
                d0["note"] = (d0.get("note", "") + f" 等肩滚转回到 ±{lim:g}°").strip()
                moved += 1
                break
        else:
            return moved
        steps.sort(key=lambda x: x["at"])
    return moved


def _timeline(steps, accel, names, t_end):
    """按 arm_test 的时间表采样（两只手臂格式），返回 时间表、{关节名: [角度]}、开始记录。"""
    joints = proto.load_arms({x: CFG / f"arm{x}" / "joints.csv" for x in ("2", "4")})
    tmp = SHOWS / "sim" / "_timeline_tmp.json"
    tmp.write_text(json.dumps({"accel": accel, "steps": steps}, ensure_ascii=False), encoding="utf-8")
    title, ss = at.load_show(tmp, joints, 400.0)
    tmp.unlink()
    home = {j.name: at.home_deg(j) for j in joints}
    by = {j.name: j for j in joints}
    tl = at.Timeline(ss, title)
    refs = {j.reply_id: home[j.name] for j in joints}
    tl.start(0.0, refs)
    T, Q, t = [], {n: [] for n in names}, 0.0
    while t < t_end:
        out, _ = tl.sample(t, refs)
        T.append(t)
        for n in names:
            r = by[n].reply_id
            Q[n].append(out.get(r, (tl.cur[r], 0.0))[0])
        t += 0.01
    return T, Q, tl.log


def fix_elbow4(steps, accel, k_min=0.05, rounds=60):
    """第四只：按时间表复查肘的负载系数，低于 k_min 的时刻，把那时最后一步肘的目标多弯 3°（最多 105°），反复直到没有。返回改的次数。"""
    import show_random as sr
    if not any(st["joint"] == "a4_elbow" for st in steps):
        return 0
    names = ["a4_shoulder_roll", "a4_shoulder_pitch", "a4_elbow", "a4_upper_arm"]
    n_fix = 0
    for _ in range(rounds):
        T, Q, log = _timeline(steps, accel, names, max(st["at"] for st in steps) + 5.0)
        bad = next((i for i in range(len(T)) if sr.elbow_load4(*(Q[n][i] for n in names)) < k_min), None)
        if bad is None:
            return n_fix
        t_bad = T[bad]
        own = [st for t0, st in log if st.joint.name == "a4_elbow" and t0 <= t_bad]
        if not own or own[-1].to >= 105:
            return n_fix
        st = own[-1]
        for d0 in steps:
            if d0["joint"] == "a4_elbow" and abs(d0["to"] - st.to) < 0.05 and abs(d0["at"] - st.at) < 0.005:
                d0["to"] = round(min(105.0, d0["to"] + 3.0), 1)
                d0["note"] = (d0.get("note", "").replace(" 肘负载过零多弯", "") + " 肘负载过零多弯").strip()
                n_fix += 1
                break
        else:
            return n_fix
    return n_fix


def fix_ua_load(steps, accel, limit, rounds=80):
    """第四只：按时间表复查大臂负载，超过 limit 的时刻把那时最后一步大臂的目标往 0° 收 5°，反复直到没有。返回改的次数。"""
    import show_random as sr
    if not any(st["joint"] == "a4_upper_arm" for st in steps):
        return 0
    names = ["a4_shoulder_roll", "a4_shoulder_pitch", "a4_elbow", "a4_upper_arm"]
    n_fix = 0
    for _ in range(rounds):
        T, Q, log = _timeline(steps, accel, names, max(st["at"] for st in steps) + 5.0)
        bad = next((i for i in range(len(T)) if sr.ua_load3(*(Q[n][i] for n in names), "4") > limit), None)
        if bad is None:
            return n_fix
        own = [st for t0, st in log if st.joint.name == "a4_upper_arm" and t0 <= T[bad]]
        if not own or abs(own[-1].to) < 2.5:
            return n_fix
        st = own[-1]
        for d0 in steps:
            if d0["joint"] == "a4_upper_arm" and abs(d0["to"] - st.to) < 0.05 and abs(d0["at"] - st.at) < 0.005:
                d0["to"] = round(d0["to"] - math.copysign(min(5.0, abs(d0["to"])), d0["to"]), 1)
                d0["note"] = (d0.get("note", "").replace(" 大臂负载超收向 0°", "") + " 大臂负载超收向 0°").strip()
                n_fix += 1
                break
        else:
            return n_fix
    return n_fix


def brake(vd, p, lo, hi, acc):
    """离限位还有 d 度时速度不超过 √(2·acc·d)：到限位前平滑减速停下，不冲过去再被截断。"""
    if hi is not None:
        vd = min(vd, math.sqrt(max(0.0, 2 * acc * (hi - p))))
    if lo is not None:
        vd = max(vd, -math.sqrt(max(0.0, 2 * acc * (p - lo))))
    return vd


def follow(y, fps, dt, home, lead, cap, acc, tau=0.08, lo=None, hi=None):
    """连续轨迹：原始角度 y（每 1/fps 一帧）→ 每 dt 一个点的参考。开头 lead 秒从 home 用余弦接到第一帧；
    之后用一阶跟随（速度 = 目标速度 + 误差/tau）跟原始轨迹，速度限 cap（数或 (往正, 往负)）、加速度限 acc，
    原始动作比关节快的地方会落后一点再追上，不会突然停下。返回 [角度]。"""
    cp, cn = (cap if isinstance(cap, tuple) else (cap, cap))
    n_lead = int(round(lead / dt))
    T = (len(y) - 1) / fps
    tgt = [home + (y[0] - home) * (0.5 - 0.5 * math.cos(math.pi * i / n_lead)) for i in range(n_lead)]
    m = int(T / dt) + 1
    for i in range(m):
        x = i * dt * fps
        k = min(int(x), len(y) - 2)
        f = x - k
        tgt.append(y[k] + (y[k + 1] - y[k]) * f)
    tgt += [tgt[-1]] * int(round(1.0 / dt))                     # 末尾留 1 s 让跟随追上
    out, p, v = [home], home, 0.0
    for i in range(1, len(tgt)):
        vt = (tgt[i] - tgt[i - 1]) / dt
        vd = brake(max(-cn, min(cp, vt + (tgt[i] - p) / tau)), p, lo, hi, acc)
        v += max(-acc * dt, min(acc * dt, vd - v))
        p += v * dt
        out.append(p)
    return out


def write_traj(TRAJ, dt, name, a):
    """连续轨迹：按实机规则逐点复查（贴腿、大臂负载、第四只肘负载、第四只肩俯仰在动时肩滚转），写仿真用（真实角度）和实机用（第二只肩俯仰换成读数）两份。"""
    import show_random as sr
    import show_merge as sm
    n = max(len(v) for v in TRAJ.values())
    for k in TRAJ:
        TRAJ[k] = TRAJ[k] + [TRAJ[k][-1]] * (n - len(TRAJ[k]))
    m = 3                                              # ±0.03 s 滑动平均：到限位时最后一帧的急停（离散刹车）磨平
    for k, v in TRAJ.items():
        lo_, hi_ = min(v), max(v)
        pad = [v[0]] * m + v + [v[-1]] * m
        w = [sum(pad[i:i + 2 * m + 1]) / (2 * m + 1) for i in range(len(v))]
        w[0] = v[0]
        TRAJ[k] = [min(hi_, max(lo_, x)) for x in w]
    joints = proto.load_arms({x: CFG / f"arm{x}" / "joints.csv" for x in ("2", "4")})
    home = {j.name: at.home_deg(j) for j in joints}
    g = lambda arm, jn, i: TRAJ[f"a{arm}_{jn}"][i] if f"a{arm}_{jn}" in TRAJ else home[f"a{arm}_{jn}"]
    for arm in ("2", "4"):
        if not any(k.startswith(f"a{arm}_") for k in TRAJ):
            continue
        leg = load = 0.0
        kmin, rp = (9.0, 0.0), 0.0
        lim = sr.UA_LOAD4 if arm == "4" else sr.UA_LOAD3
        for i in range(n):
            r, p, e, u = (g(arm, x, i) for x in ("shoulder_roll", "shoulder_pitch", "elbow", "upper_arm"))
            if p < sr.PITCH_BODY2_FAST and e > sr.ELBOW_BODY2 and r < sr.ROLL_BODY2_FAST and u < sr.UA_BODY2:
                leg += dt
            load = max(load, sr.ua_load3(r, p, e, u, arm))
            if arm == "4":
                kmin = min(kmin, (sr.elbow_load4(r, p, e, u), i * dt))
                if i and abs(p - g(arm, "shoulder_pitch", i - 1)) / dt > 3 and abs(r) > sr.ROLL_FOR_PITCH4 + 1:
                    rp += dt
        msg = f"  {'右手（第二只）' if arm == '2' else '左手（第四只）'} 轨迹复查：贴腿姿势 {leg:.2f} s、大臂负载最大 {load:.2f}（上限 {lim:g}）"
        if arm == "4":
            msg += f"、肘负载最小 {kmin[0]:+.2f}（{kmin[1]:.1f} s）、肩俯仰在动时肩滚转超出 ±{sr.ROLL_FOR_PITCH4} {rp:.2f} s"
        print(msg)
    title = f"{name}（动作数据转换，连续轨迹）"
    info = f"csv_to_show.py --traj 从 {a.csv.name} 转换（{a.fps:g} 帧/s，每 {dt * 1000:g} ms 一个点，开头 {a.lead:g} s 从回零位置接过去）。"
    # 存 0.001°：存 0.01° 时慢处相邻两点常相等，参考速度在 0 和 1°/s 之间跳
    sim = {"title": title, "说明": info, "traj": {"dt": dt, "joints": {k: [round(x, 3) for x in v] for k, v in TRAJ.items()}}}
    p1 = SHOWS / "sim" / f"{name}_traj.json"
    p1.write_text(json.dumps(sim, ensure_ascii=False), encoding="utf-8")
    hw = json.loads(json.dumps(sim))
    if "a2_shoulder_pitch" in hw["traj"]["joints"]:
        phys, read, lo, h2 = sm.a2_pitch_tables()
        rd = [max(lo, sm.interp(x, phys, read)) for x in TRAJ["a2_shoulder_pitch"]]
        rd[0] = h2                                                    # 起点就是第二只的回零读数
        k = int(round(0.08 / dt))                                     # 换算表在 45° 处拐弯（读数速度突变）：±0.08 s 滑动平均
        pad = [rd[0]] * k + rd + [rd[-1]] * k
        rd = [sum(pad[i:i + 2 * k + 1]) / (2 * k + 1) for i in range(len(rd))]
        rd[0] = h2
        hw["traj"]["joints"]["a2_shoulder_pitch"] = [round(max(lo, x), 3) for x in rd]
        hw["title"] = title + "（第二只肩俯仰已换成读数）"
    (SHOWS / "sim" / "hw").mkdir(parents=True, exist_ok=True)
    p2 = SHOWS / "sim" / "hw" / f"{name}_traj_map.json"
    p2.write_text(json.dumps(hw, ensure_ascii=False), encoding="utf-8")
    print(f"{p1}（仿真）"); print(f"{p2}（实机），{(n - 1) * dt:.1f} s")


def follow_pair(yr, yp, fps, dt, home_r, home_p, lead, cap_r, cap_p, acc_r, acc_p, lim, tau=0.08, rlim=(None, None), plim=(None, None)):
    """第四只肩滚转、肩俯仰一起跟随（同 follow），并保证肩俯仰只在肩滚转 ±lim 以内动：
    肩俯仰往后 0.3 s 还要动时，肩滚转的目标压在 ±lim；肩滚转在 ±lim 外时肩俯仰原地等。返回 (滚转, 俯仰)。"""
    def resample(y, home):
        n_lead = int(round(lead / dt))
        out = [home + (y[0] - home) * (0.5 - 0.5 * math.cos(math.pi * i / n_lead)) for i in range(n_lead)]
        m = int((len(y) - 1) / fps / dt) + 1
        for i in range(m):
            x = i * dt * fps
            k = min(int(x), len(y) - 2)
            out.append(y[k] + (y[k + 1] - y[k]) * (x - k))
        return out + [out[-1]] * int(round(1.5 / dt))
    tr, tp = resample(yr, home_r), resample(yp, home_p)
    crp, crn = cap_r if isinstance(cap_r, tuple) else (cap_r, cap_r)
    cpp, cpn = cap_p if isinstance(cap_p, tuple) else (cap_p, cap_p)
    look = int(round(0.3 / dt))
    R, P = [home_r], [home_p]
    r, pp, vr, vp = home_r, home_p, 0.0, 0.0
    for i in range(1, len(tr)):
        fut = max(abs(x - pp) for x in tp[i:i + look])
        gr = tr[i]
        hold, stop = lim - 6.0, lim - 4.0            # 留余量：肩俯仰要刹车的时间里肩滚转还会往外走一点
        if fut > 2.0 and abs(gr) > hold:
            gr = math.copysign(hold, gr if abs(r) <= stop else r)
        vt = (tr[i] - tr[i - 1]) / dt if gr == tr[i] else 0.0
        vd = brake(max(-crn, min(crp, vt + (gr - r) / tau)), r, rlim[0], rlim[1], acc_r)
        vr += max(-acc_r * dt, min(acc_r * dt, vd - vr))
        r += vr * dt
        if abs(r) > stop:                             # 肩滚转快到 ±lim 或在外面：肩俯仰刹住等着
            vd = 0.0
        else:
            vt = (tp[i] - tp[i - 1]) / dt
            vd = brake(max(-cpn, min(cpp, vt + (tp[i] - pp) / tau)), pp, plim[0], plim[1], acc_p)
        vp += max(-acc_p * dt, min(acc_p * dt, vd - vp))
        if abs(r) > stop and abs(vp) < acc_p * dt:
            vp = 0.0
        pp += vp * dt
        R.append(r); P.append(pp)
    return R, P


def speed_for(dist, T, acc):
    """梯形加减速在 T 秒里走完 dist 要的巡航速度；做不到返回 None。"""
    disc = (acc * T) ** 2 - 4 * acc * dist
    return None if disc < 0 else (acc * T - math.sqrt(disc)) / 2


def joint_steps(name, t, y, home, a, acc, cap, min_step, floor=None):
    """一个关节 → [(开始时刻, 目标, 速度, 说明)]（时刻已加 lead）。"""
    idx = rdp(t, y, a.tol)
    segs = []                                          # (t0, t1, y0, y1)
    for i, k in zip(idx, idx[1:]):
        segs.append([t[i], t[k], y[i], y[k]])
    runs = []                                          # 同方向的段并起来；小来回当停住
    for s in segs:
        d = s[3] - s[2]
        if abs(d) < min_step / 2 or abs(d) / max(s[1] - s[0], 1e-6) < a.hold_speed:
            continue                                   # 停住（慢慢漂的也算）
        if runs and (runs[-1][3] - runs[-1][2]) * d > 0 and abs(runs[-1][1] - s[0]) < 1e-9:
            runs[-1][1], runs[-1][3] = s[1], s[3]
        else:
            runs.append(list(s))
    out, cur = [], home
    if abs(y[0] - home) >= 1.0:                        # 开头：回零位置 → 第一帧姿势
        d = abs(y[0] - home)
        v = max(FLOOR[name], min(cap if not isinstance(cap, tuple) else min(cap), d / (0.8 * a.lead)))
        out.append((0.0, y[0], v, "到起始姿势"))
        cur = y[0]
    for t0, t1, _, y1 in runs:
        d = abs(y1 - cur)
        if d < min_step:
            continue
        v = speed_for(d, 0.95 * (t1 - t0), acc)
        note = ""
        if v is None:
            v, note = math.sqrt(acc * d), f"加速度 {acc:g} 不够，晚到 {2 * math.sqrt(d / acc) - (t1 - t0):.2f} s"
        start = t0
        fl = FLOOR[name] if floor is None else (floor if not isinstance(floor, tuple) else (floor[0] if y1 >= cur else floor[1]))
        if v < fl:                                     # 提速后放在这一段的正中间走（和别的关节仍大致同时到）
            v, note = fl, f"提到下限 {fl:g}°/s"
            start = t0 + max(0.0, (t1 - t0 - (d / v + v / acc)) / 2)
        cp = cap if not isinstance(cap, tuple) else (cap[0] if y1 >= cur else cap[1])   # (往正, 往负) 分开的上限
        if v > cp:
            note = f"要 {v:.0f}°/s，压到上限 {cp:g}°/s，晚到 {d / cp + cp / acc - (t1 - t0):.2f} s"
            v = cp
        out.append((a.lead + start, y1, v, note))
        cur = y1
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path)
    ap.add_argument("--fps", type=float, default=30.0, help="CSV 的帧率（默认 30）")
    ap.add_argument("--name", help="编排名（默认取 CSV 文件名第一个 __ 之前的部分）")
    ap.add_argument("--tol", type=float, default=2.0, help="关键帧误差 °（默认 2）")
    ap.add_argument("--min-step", type=float, default=3.0, help="小于它的来回当停住 °（默认 3）")
    ap.add_argument("--min-range", type=float, default=4.0, help="整段范围小于它的关节不动、停在回零位置 °（默认 4）")
    ap.add_argument("--accel", type=float, help="加速度 °/s²（默认按关节：同快速随机编排，第四只 肩滚转 1200、肩俯仰 700、肘 1300、大臂 1300、小臂 1600）")
    ap.add_argument("--lead", type=float, default=2.0, help="开头从回零位置走到第一帧姿势的时间 s（默认 2）")
    ap.add_argument("--hold-speed", type=float, default=6.0, help="平均速度低于它的段当停住 °/s（默认 6）")
    ap.add_argument("--fit", action="store_true",
                    help="按实机规则改姿势：贴腿姿势时大臂不往里转过 −5°，大臂负载超上限时大臂往 0° 收（输出名加 _fit）")
    ap.add_argument("--fix-elbow", action="store_true",
                    help="第四只：按时间表复查肘负载系数 < 0.05 的时刻，把那一步肘多弯（会加大大臂负载，舞蹈 11-06 试过把大臂负载推到 0.94，默认不开）")
    ap.add_argument("--fit-window", type=float, default=0.4,
                    help="--fit 收大臂时前后各提前/延后这么多秒（实机按时间表走会早到晚到，快的舞蹈用 0.8）")
    ap.add_argument("--ua-load", type=float, help="--fit 的大臂负载上限（默认第四只 0.55、第二只 0.65；给 9 = 不按负载收，只防贴腿，输出名加 _body）")
    ap.add_argument("--limit", default="",
                    help="再收紧某些关节的范围：'elbow=100' 或 'elbow=100,a2_upper_arm=-25:80'（一个数 = 上限；lo:hi = 上下限；a2_/a4_ 前缀只管那只手臂）")
    ap.add_argument("--traj", action="store_true",
                    help="输出连续轨迹（每 0.01 s 一个点，arm_test 按时间连续跟，不一步一步停）：shows/sim/<名>_traj.json（仿真用）、"
                         "shows/sim/hw/<名>_traj_map.json（第二只肩俯仰已换成读数，实机用）")
    ap.add_argument("--cap", default="",
                    help="改某些关节的速度上限 °/s：'a2_elbow=90' 或分方向 'a2_elbow=200/90'（往正/往负；a2_/a4_ 前缀只管那只手臂，不加前缀两只都管）")
    ap.add_argument("--floor", default="",
                    help="改某些关节的最低速度 °/s：'a2_elbow=110/50'（往正/往负；慢了容易卡，a2_/a4_ 前缀只管那只手臂）")
    ap.add_argument("--min-move", default="",
                    help="某些关节小于这么多度的来回不走、停着：'a2_elbow=16'（跟不上的小抖动，a2_/a4_ 前缀只管那只手臂）")
    ap.add_argument("--smooth", type=float, default=0.0,
                    help="出步前把每列按这么长（s）做滑动平均，去掉重定向的一帧跳变（默认 0 = 不平滑；快的舞蹈用 0.1）")
    ap.add_argument("--roll-pitch", type=float,
                    help="第四只：肩滚转超出 ±这个角度时肩俯仰不动（默认 30，同 show_random 的 ROLL_FOR_PITCH4；0 = 不管）")
    a = ap.parse_args()
    extra = {}                                       # (手臂 或 None, 关节) → (下限, 上限)
    for item in filter(None, (x.strip() for x in a.limit.split(","))):
        k, v = (x.strip() for x in item.split("="))
        arm_k = None
        if k[:3] in ("a2_", "a4_"):
            arm_k, k = k[1], k[3:]
        lo_, hi_ = (float(x) for x in v.split(":")) if ":" in v else (-1e9, float(v))
        if k not in MAP:
            raise SystemExit(f"--limit 关节名 {k} 不对（{', '.join(MAP)}，可加 a2_ / a4_ 前缀只管一只手臂）")
        extra[(arm_k, k)] = (lo_, hi_)

    def lim_of(arm, real, lo, hi):
        for key in ((None, real), (arm, real)):
            if key in extra:
                lo, hi = max(lo, extra[key][0]), min(hi, extra[key][1])
        return lo, hi
    for item in filter(None, (x.strip() for x in a.cap.split(","))):
        k, v = (x.strip() for x in item.split("="))
        arms_k = (k[1],) if k[:3] in ("a2_", "a4_") else ("2", "4")
        k = k[3:] if k[:3] in ("a2_", "a4_") else k
        if k not in MAP:
            raise SystemExit(f"--cap 关节名 {k} 不对（{', '.join(MAP)}）")
        for ak in arms_k:
            CAP[ak][k] = tuple(float(x) for x in v.split("/")) if "/" in v else float(v)   # "200/90" = 往正 200、往负 90
    floors = {}
    for item in filter(None, (x.strip() for x in a.floor.split(","))):
        k, v = (x.strip() for x in item.split("="))
        arms_k = (k[1],) if k[:3] in ("a2_", "a4_") else ("2", "4")
        k = k[3:] if k[:3] in ("a2_", "a4_") else k
        for ak in arms_k:
            floors[(ak, k)] = tuple(float(x) for x in v.split("/")) if "/" in v else float(v)
    minmove = {}
    for item in filter(None, (x.strip() for x in a.min_move.split(","))):
        k, v = (x.strip() for x in item.split("="))
        arms_k = (k[1],) if k[:3] in ("a2_", "a4_") else ("2", "4")
        k = k[3:] if k[:3] in ("a2_", "a4_") else k
        for ak in arms_k:
            minmove[(ak, k)] = float(v)
    name = (a.name or a.csv.stem.split("__")[0].lower()) + (("_body" if (a.ua_load or 0) >= 2 else "_fit") if a.fit else "")

    rows = list(csv.reader(a.csv.open(encoding="utf-8-sig")))
    head, data = rows[0], [[float(x) for x in r] for r in rows[1:] if r]
    col = {h: i for i, h in enumerate(head)}
    t = [k / a.fps for k in range(len(data))]
    print(f"{a.csv.name}：{len(data)} 帧，按 {a.fps:g} 帧/s = {t[-1]:.1f} s")
    for side in ("L", "R"):                          # 侧平举接近水平时的等价解跳变摊开
        cp, cy, cr = (col.get(f"{side}_{x}") for x in ("shoulder_pitch", "shoulder_yaw", "shoulder_roll"))
        if None in (cp, cy, cr):
            continue
        pp, yy, eps = unflip([r[cp] for r in data], [r[cy] for r in data], [r[cr] for r in data])
        for r, u, v in zip(data, pp, yy):
            r[cp], r[cy] = u, v
        if eps:
            print(f"  {SIDE_LABEL[side]} 侧平举接近水平时肩滚转、大臂在等价解之间跳了 {len(eps)} 段，摊开："
                  + "、".join(f"{a0 / a.fps:.2f}～{b0 / a.fps:.2f} s（{abs(o):.0f}°）" for a0, b0, o in eps))
    if a.smooth > 0:                                 # 滑动平均（两端按边上的值补齐）
        k = max(1, int(round(a.smooth * a.fps)))
        for ci in range(1, len(head)):
            v = [r[ci] for r in data]
            pad = [v[0]] * k + v + [v[-1]] * k
            cs = [0.0]
            for x in pad:
                cs.append(cs[-1] + x)
            for i, r in enumerate(data):
                r[ci] = (cs[i + 2 * k + 1] - cs[i]) / (2 * k + 1)
        print(f"  每列按 ±{k / a.fps:.2f} s 滑动平均")

    import show_random as sr
    steps, moving, accel = [], set(), {}
    TRAJ, TRAJ_DT, YSRC = {}, 0.01, {}
    for side in ("R", "L"):
        arm = ARM_OF[side]
        joints = {j.name: j for j in proto.load_joints(CFG / f"arm{arm}" / "joints.csv")}
        RAW, Y = {}, {}
        for real, (suf, sgn) in MAP.items():
            c = f"{side}_{suf}"
            j = joints[real]
            lo, hi = lim_of(arm, real, j.min_deg + at.LIMIT_MARGIN_DEG, j.max_deg - at.LIMIT_MARGIN_DEG)
            RAW[real] = [sgn * r[col[c]] for r in data] if c in col else [at.home_deg(j)] * len(data)
            Y[real] = [min(max(v, lo), hi) for v in RAW[real]]
        CL = {real: list(Y[real]) for real in MAP}       # 只夹限位（报告用）
        moves = {real: max(RAW[real]) - min(RAW[real]) >= a.min_range for real in MAP}
        seq = False
        lim = sr.ROLL_FOR_PITCH4 if a.roll_pitch is None else a.roll_pitch
        if arm == "4" and lim > 0 and moves["shoulder_pitch"] and moves["shoulder_roll"]                 and max(abs(x) for x in Y["shoulder_roll"]) > lim:
            # 第四只：肩滚转超出 ±lim 时肩俯仰不动（11-06 两次都在肩滚转过 48° 时肩俯仰在 40° 推不动）。
            # 逐帧模拟：肩俯仰没到位时肩滚转先停在 ±lim；肩滚转在 ±lim 外时肩俯仰停住，等滚转回来再追
            cr4, cp4 = (min(c) if isinstance(c, tuple) else c for c in (CAP["4"]["shoulder_roll"], CAP["4"]["shoulder_pitch"]))
            vr, vp = cr4 / a.fps, cp4 / a.fps
            r, pp = Y["shoulder_roll"][0], Y["shoulder_pitch"][0]
            R2, P2, held = [], [], 0
            seq = True
            for k in range(len(data)):
                rt, pt = Y["shoulder_roll"][k], Y["shoulder_pitch"][k]
                out = abs(r) > lim + 0.01
                if not out:
                    pp += max(-vp, min(vp, pt - pp))
                else:
                    held += abs(pt - pp) > 1.0
                # 往后 0.5 s 里肩俯仰还要动（滚转在外面时 > 12° 才算，小的变化不管、停着）→ 滚转不出 ±lim / 先收回来
                fut = max(abs(x - pp) for x in Y["shoulder_pitch"][k:k + int(0.5 * a.fps) + 1])
                if fut > (12.0 if out else 2.0) and abs(rt) > lim:
                    rt = math.copysign(lim, r if out else rt)
                r += max(-vr, min(vr, rt - r))
                R2.append(r); P2.append(pp)
            Y["shoulder_roll"], Y["shoulder_pitch"] = R2, P2
            print(f"  {SIDE_LABEL[side]} 肩俯仰只在肩滚转 ±{lim:g}° 以内动（--roll-pitch）：滚转先停在 ±{lim:g}° 等肩俯仰到位，"
                  f"往回时滚转先收回来；肩俯仰等了 {held / a.fps:.1f} s")
        if a.fit and any(moves.values()):
            # 逐帧算大臂最多能往外/往里转多少（贴腿姿势 ≤ |UA_BODY2|+…，大臂负载 ≤ 上限），
            # 再取 ±W 帧里最严的、做滑动平均，得到平滑的上限曲线，大臂 = 原值夹到这条曲线里
            q = {real: (Y[real] if moves[real] else [at.home_deg(joints[real])] * len(data)) for real in MAP}
            if arm == "4" and moves["elbow"]:
                # 第四只肘的负载过零时肘会过齿轮间隙冲一下：负载系数 < 0.08 的帧把肘弯到够为止（手臂往后摆时小臂别往后指），平滑后取较大的
                need = []
                for k in range(len(data)):
                    r, p_, e, u = (q[x][k] for x in ("shoulder_roll", "shoulder_pitch", "elbow", "upper_arm"))
                    e2 = e
                    while e2 < 105 and sr.elbow_load4(r, p_, e2, u) < 0.08:
                        e2 += 1.0
                    need.append(e2 if e2 > e + 0.5 else 0.0)
                W = max(1, int(round(a.fit_window * a.fps)))
                env = [max(need[max(0, k - W):k + W + 1]) for k in range(len(need))]
                env = [sum(env[max(0, k - W):k + W + 1]) / len(env[max(0, k - W):k + W + 1]) for k in range(len(env))]
                el = [max(e, f) for e, f in zip(q["elbow"], env)]
                n_el = sum(x > y + 0.5 for x, y in zip(el, q["elbow"]))
                if n_el:
                    q["elbow"] = Y["elbow"] = el
                    print(f"  {SIDE_LABEL[side]} --fit：肘负载过零的 {n_el} 帧肘多弯一点（负载系数 ≥ 0.08），肘最多 {max(el):.0f}°")
            limit = a.ua_load or ((sr.UA_LOAD4 if arm == "4" else sr.UA_LOAD3) - 0.05)
            cap = []
            for k in range(len(data)):
                r, p, e, u = q["shoulder_roll"][k], q["shoulder_pitch"][k], q["elbow"][k], q["upper_arm"][k]
                m = abs(u)
                if u < 0 and p < sr.PITCH_BODY2_FAST + 8 and e > sr.ELBOW_BODY2 - 15 and r < sr.ROLL_BODY2_FAST + 8:   # 留余量（实机按时间表走会早到晚到），肘 > 15° 就算（坐着时手离大腿更近）
                    m = min(m, abs(sr.UA_BODY2) - 2)
                while m > 0.5 and sr.ua_load3(r, p, e, math.copysign(m, u), arm) > limit:
                    m -= 0.5
                cap.append(m if m < abs(u) - 1e-9 else 90.0)    # 没被规则收的帧上限放到 90°（不然滑动取最小会把正常的峰削掉；不用无穷大，滑动平均才有斜坡）
            W = max(1, int(round(a.fit_window * a.fps)))
            env = [min(cap[max(0, k - W):k + W + 1]) for k in range(len(cap))]
            env = [sum(env[max(0, k - W):k + W + 1]) / len(env[max(0, k - W):k + W + 1]) for k in range(len(env))]
            ua = [math.copysign(min(abs(u), m), u) for u, m in zip(q["upper_arm"], env)]
            changed = sum(abs(x - y) > 0.5 for x, y in zip(ua, q["upper_arm"]))
            Y["upper_arm"] = ua
            moves["upper_arm"] = max(ua) - min(ua) >= a.min_range
            print(f"  {SIDE_LABEL[side]} --fit：大臂 {changed} 帧往 0° 收（贴腿姿势、大臂负载 ≤ {limit:.2f}），"
                  f"改成 {min(ua):+.1f}～{max(ua):+.1f}°（原来 {min(CL['upper_arm']):+.1f}～{max(CL['upper_arm']):+.1f}°）")
        for real, (suf, sgn) in MAP.items():
            c = f"{side}_{suf}"
            if c not in col:
                continue
            j = joints[real]
            lo, hi = lim_of(arm, real, j.min_deg + at.LIMIT_MARGIN_DEG, j.max_deg - at.LIMIT_MARGIN_DEG)
            raw, y = RAW[real], Y[real]
            clip = [k for k, (u, v) in enumerate(zip(raw, CL[real])) if abs(u - v) > 0.05]
            msg = f"  {SIDE_LABEL[side]} {LABEL[real]}：{min(raw):+6.1f}～{max(raw):+6.1f}°"
            if clip:
                msg += f"，{len(clip)} 帧超出实机范围 {lo:+g}..{hi:+g}° → 夹到边上（最多超 {max(abs(raw[k] - CL[real][k]) for k in clip):.1f}°）"
            if not moves[real]:
                print(msg + "，几乎不动 → 不出步，停在回零位置")
                continue
            acc = a.accel or ACCEL[arm][real]
            if a.traj:
                jlo, jhi = j.min_deg + at.LIMIT_MARGIN_DEG, j.max_deg - at.LIMIT_MARGIN_DEG   # 只按关节限位夹（--limit 的范围跟随时会冲过一点，不夹，免得开头从回零位置跳过去）
                YSRC[(arm, real)] = (y, at.home_deg(j), acc, jlo, jhi, lo, hi)
                h0 = at.home_deg(j)
                TRAJ[f"a{arm}_{real}"] = [min(jhi, max(jlo, x)) for x in
                                          follow(y, a.fps, TRAJ_DT, h0, a.lead, CAP[arm][real], acc,
                                                 lo=lo if h0 >= lo else None, hi=hi if h0 <= hi else None)]   # 到限位前减速；最后再按关节限位夹一次
                vmax = max(abs(q1 - q0) for q0, q1 in zip(TRAJ[f"a{arm}_{real}"], TRAJ[f"a{arm}_{real}"][1:])) / TRAJ_DT
                lagv = max((abs(y[k + 1] - y[k]) * a.fps for k in range(len(y) - 1)), default=0)
                print(msg + f"，原始最快 {lagv:.0f}°/s → 轨迹最快 {vmax:.0f}°/s")
                moving.add(arm)
                continue
            ms = max(a.min_step, 8.0) if (seq and real == "shoulder_pitch") else a.min_step   # 滚转在外面时肩俯仰的小起伏不跟（跟了会和滚转重叠）
            ms = max(ms, minmove.get((arm, real), 0.0))
            js = joint_steps(real, t, y, at.home_deg(j), a, acc, CAP[arm][real], ms, floors.get((arm, real)))
            vmax = max((abs(y[k + 1] - y[k]) * a.fps for k in range(len(y) - 1)), default=0)
            print(msg + f"，原始最快 {vmax:.0f}°/s，{len(js)} 步")
            for at_, to, v, note in js:
                steps.append({"at": round(at_, 2), "joint": f"a{arm}_{real}", "to": round(to, 1), "speed": round(v, 1),
                              **({"note": note} if note else {})})
                if note and note != "到起始姿势":
                    print(f"      {at_:5.2f} s → {to:+.1f}°：{note}")
            moving.add(arm)
            accel[f"a{arm}_{real}"] = acc
    if a.traj:
        lim4 = sr.ROLL_FOR_PITCH4 if a.roll_pitch is None else a.roll_pitch
        if lim4 > 0 and ("4", "shoulder_roll") in YSRC and ("4", "shoulder_pitch") in YSRC:
            (yr, hr, ar, lr, hr2, rl, rh), (yp, hp, ap_, lp, hp2, pl, ph) = YSRC[("4", "shoulder_roll")], YSRC[("4", "shoulder_pitch")]
            R4, P4 = follow_pair(yr, yp, a.fps, TRAJ_DT, hr, hp, a.lead, CAP["4"]["shoulder_roll"], CAP["4"]["shoulder_pitch"], ar, ap_, lim4,
                                 rlim=(rl if hr >= rl else None, rh if hr <= rh else None),
                                 plim=(pl if hp >= pl else None, ph if hp <= ph else None))
            TRAJ["a4_shoulder_roll"] = [min(hr2, max(lr, x)) for x in R4]
            TRAJ["a4_shoulder_pitch"] = [min(hp2, max(lp, x)) for x in P4]
            print(f"  左手（第四只）肩滚转、肩俯仰一起跟随：肩俯仰只在肩滚转 ±{lim4:g}° 以内动")
        write_traj(TRAJ, TRAJ_DT, name, a)
        return
    steps.sort(key=lambda s: s["at"])
    import show_random as sr2
    for st in steps:                                 # 第二只的肘不停在紧段 51～62°（停在那里会卡住，见 show_random）
        if st["joint"] == "a2_elbow" and sr2.ELBOW_TIGHT2[0] <= st["to"] <= sr2.ELBOW_TIGHT2[1]:
            lo_t, hi_t = sr2.ELBOW_TIGHT2
            st["to"] = lo_t - 1.0 if st["to"] - lo_t < hi_t - st["to"] else hi_t + 1.0
            st["note"] = (st.get("note", "") + " 第二只肘避开紧段 51～62°").strip()
    lim4 = sr2.ROLL_FOR_PITCH4 if a.roll_pitch is None else a.roll_pitch
    if lim4 > 0:
        n_mv = delay_pitch(steps, accel, lim4)
        if n_mv:
            print(f"  左手（第四只）按时间表复查：{n_mv} 步肩俯仰推迟到肩滚转回到 ±{lim4:g}° 以内")
    if a.fit and a.ua_load and a.ua_load < 2:
        n_ua = fix_ua_load(steps, accel, a.ua_load)
        if n_ua:
            print(f"  左手（第四只）按时间表复查：大臂负载超 {a.ua_load:g}，大臂目标往 0° 收了 {n_ua} 次（每次 5°）")
    if a.fix_elbow:
        n_el = fix_elbow4(steps, accel)
        if n_el:
            print(f"  左手（第四只）按时间表复查：肘负载过零，肘的目标多弯了 {n_el} 次（每次 3°）")
    info = (f"csv_to_show.py 从 {a.csv.name} 转换（{a.fps:g} 帧/s，实机角度 = 符号 × CSV，右手 = 第二只、左手 = 第四只；"
            f"关键帧误差 {a.tol:g}°，加速度 {a.accel or '按关节'}，开头 {a.lead:g} s 走到起始姿势）。")
    dual = {"title": f"{name}（动作数据转换）", "说明": info, "accel": accel, "steps": steps}
    (SHOWS / "sim").mkdir(parents=True, exist_ok=True)
    p = SHOWS / "sim" / f"{name}.json"
    p.write_text(json.dumps(dual, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{p}：{len(steps)} 步（两只手臂格式，python show_sim.py {p.relative_to(HERE.parent).as_posix().replace('shows/', '../shows/')} 预览）")
    if len(moving) == 1:
        arm = moving.pop()
        pre = f"a{arm}_"
        single = {"title": dual["title"], "说明": info,
                  "accel": {k[len(pre):]: v for k, v in accel.items()},
                  "steps": [dict(s, joint=s["joint"][len(pre):]) for s in steps]}
        q = SHOWS / f"arm{arm}_{name}.json"
        q.write_text(json.dumps(single, ensure_ascii=False, indent=1), encoding="utf-8")
        joints = proto.load_joints(CFG / f"arm{arm}" / "joints.csv")
        title, ss = at.load_show(q, joints, 400.0)
        at.plan_show(ss, {j.name: at.home_deg(j) for j in joints})
        print(f"{q}：只有第{'二' if arm == '2' else '四'}只在动，单只手臂编排（arm_test.py show --arm {arm}）")
        import show_random as sr
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            sr.check_arm2(q, sr.ROLL_BODY2_FAST, sr.PITCH_BODY2_FAST, arm)
        print("  " + buf.getvalue().strip().replace("\n", "\n  "))


if __name__ == "__main__":
    main()
