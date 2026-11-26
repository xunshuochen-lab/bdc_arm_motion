"""编排仿真：用 MuJoCo 机器人模型按 arm_test.py show 同样的时间表（Timeline：到时间且该关节空闲才开始、平滑加减速，
走完停 1 s 再以 30°/s 回零）回放编排，渲染成视频；查手臂外壳离身体/另一只手臂多近，再按 show_random 的实机规则查一遍。

    python show_sim.py ../shows/sim/hello.json                     # 两只手臂（--arm 24，关节名 a2_… 右手 / a4_… 左手）
    python show_sim.py ../shows/arm2_wave.json --arm 2             # 单只：第二只 = 右手（--arm 4 = 左手）
    python show_sim.py ../shows/sim/hello.json --sheet             # 另存一张关键帧拼图（png）
    python show_sim.py ../shows/sim/hello.json --no-video          # 只做检查

对角度（实机 ↔ 模型）：
    python show_sim.py --pose "a2_shoulder_roll=40,a2_elbow=60"    # 实机角度 → 打印模型滑块值（rad）+ 存三视角图
    python show_sim.py --pose "a2_shoulder_roll=40" --view         # 同上，另开 MuJoCo 窗口（可转视角，关窗口结束）
    python show_sim.py --sim "R_shoulder_pitch=-0.7,R_elbow=1.05"  # MuJoCo 滑块值 → 实机角度

输出：sim/videos/<编排名>.mp4（左：斜前方，右：正前方）；--pose/--sim 存 sim/videos/pose.png。

角度换算：模型值（rad）= 零位 + 符号 × 实机角度（换成 rad）；实机角度 = 符号 × (模型值 − 零位)。
    实机关节        模型关节               符号   （实机：垂下 0；肩滚转 + 往前、肩俯仰 + 往外、大臂 + 往外转、肘 + 弯、小臂 + 往外）
    肩滚转          X_shoulder_pitch       −1
    肩俯仰          X_shoulder_roll        +1
    大臂            X_shoulder_yaw         −1
    肘              X_elbow                +1
    小臂            X_forearm_roll         −1
零位 SIM_ZERO = 用户 2026-11-05 在 MuJoCo 里摆的实机零位（截图读数）；右手截图里没调的关节取 0。

间距检查用模型的外观网格（看到的外壳）：大臂远端一半、小臂、手、手指 对 躯干/腰/头/腿 和 另一只手臂，
小于 CLEAR_MM 记为“太近”（编排开始的垂手姿势本来就近的，只在比开始时更近 2 mm 以上才算）。
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
import mujoco
import imageio.v2 as imageio
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "win"))
import arm_protocol as proto  # noqa: E402
import arm_test as at  # noqa: E402

URDF = Path(os.environ.get("ARM_URDF", "robot.urdf"))   # 机器人 URDF 不随仓库发布：设环境变量 ARM_URDF 指向自己的模型（关节名、连杆名见下面 MAP / ARM_CHAIN）
SIDE = {"2": "R", "3": "L", "4": "L"}                 # 第二只 = 右手；第三只（已烧）、第四只 = 左手
ARM_OF = {"R": "2", "L": "4"}
SIDE_LABEL = {"L": "左手", "R": "右手"}
SIM_ZERO = {                                          # 实机零位在模型里的关节值（rad）
    "L": {"shoulder_pitch": -0.151, "shoulder_roll": -0.698, "shoulder_yaw": 0.0419, "elbow": 0.0, "forearm_roll": -0.014},
    "R": {"shoulder_pitch": 0.0, "shoulder_roll": -0.698, "shoulder_yaw": 0.0, "elbow": 0.0, "forearm_roll": 0.0},
}
MAP = {                                               # 实机关节 → (模型关节后缀, 符号)
    "shoulder_roll": ("shoulder_pitch", -1.0),
    "shoulder_pitch": ("shoulder_roll", +1.0),
    "upper_arm": ("shoulder_yaw", -1.0),
    "elbow": ("elbow", +1.0),
    "forearm": ("forearm_roll", -1.0),
}
ORDER = ["shoulder_roll", "shoulder_pitch", "upper_arm", "elbow", "forearm"]
LABEL = {"shoulder_roll": "肩滚转", "shoulder_pitch": "肩俯仰", "upper_arm": "大臂", "elbow": "肘", "forearm": "小臂"}
FINGERS = ("thumb", "index", "middle", "ring", "little")
ARM_CHAIN = ("drum", "humerus", "upper_arm", "forearm", "forearm_lower", "hand")
PROBE = ("upper_arm", "forearm", "forearm_lower", "hand")            # + 手指；大臂只取离肩关节 > UA_SKIP_M 的部分
PROBE_LABEL = {"upper_arm": "大臂", "forearm": "小臂", "forearm_lower": "小臂下段", "hand": "手", "finger": "手指"}
UA_SKIP_M = 0.028
CLEAR_MM = 15.0                                      # 外壳间距小于它算太近（实机跟踪误差 + 肘 5° 间隙）
CHECK_HZ = 60
FPS = 30
SHOW_DWELL = 1.0                                     # arm_test.py show 编排走完停 --dwell（默认 1 s）再回零
W, H = 720, 720                                      # 每个视角的画面大小；视频 = 两个视角并排
FONT = "C:/Windows/Fonts/msyh.ttc"


def build_model():
    """URDF + 地面、天空、灯光；地面放在脚底。"""
    if not URDF.exists():
        raise SystemExit(f"找不到机器人模型 {URDF}：设环境变量 ARM_URDF 指向自己的 URDF（见 docs/simulation.md）")
    m0 = mujoco.MjModel.from_xml_path(str(URDF))
    d0 = mujoco.MjData(m0)
    mujoco.mj_kinematics(m0, d0)
    zmin = 0.0
    for g in range(m0.ngeom):
        if m0.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = m0.geom_dataid[g]
            v0, nv = m0.mesh_vertadr[mid], m0.mesh_vertnum[mid]
            v = m0.mesh_vert[v0:v0 + nv] @ d0.geom_xmat[g].reshape(3, 3).T + d0.geom_xpos[g]
            zmin = min(zmin, float(v[:, 2].min()))

    spec = mujoco.MjSpec.from_file(str(URDF))
    spec.visual.global_.offwidth, spec.visual.global_.offheight = W, H
    spec.visual.quality.shadowsize = 4096
    spec.visual.headlight.ambient = [0.28, 0.28, 0.30]
    spec.visual.headlight.diffuse = [0.45, 0.45, 0.45]
    spec.visual.headlight.specular = [0.05, 0.05, 0.05]
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.36, 0.42, 0.50], rgb2=[0.04, 0.05, 0.07], width=512, height=3072)
    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.22, 0.24, 0.27], rgb2=[0.17, 0.18, 0.21], mark=mujoco.mjtMark.mjMARK_EDGE,
                     markrgb=[0.30, 0.32, 0.36], width=512, height=512)
    mat = spec.add_material(name="floor", texrepeat=[8, 8], texuniform=True, reflectance=0.15)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1.5, 1.5, 0.05],
                            pos=[0, 0, zmin - 0.001], material="floor", contype=0, conaffinity=0, group=1)
    spec.worldbody.add_light(name="key", pos=[0.9, -0.5, 1.2], dir=[-0.6, 0.35, -0.75], castshadow=True,
                             diffuse=[0.55, 0.55, 0.52], specular=[0.15, 0.15, 0.15], cutoff=40, exponent=5)
    spec.worldbody.add_light(name="fill", pos=[0.6, 0.8, 0.6], dir=[-0.5, -0.7, -0.4], castshadow=False,
                             diffuse=[0.25, 0.27, 0.30], specular=[0, 0, 0], cutoff=60)
    return spec.compile()


def real_to_sim(side, real, deg):
    suf, sgn = MAP[real]
    return SIM_ZERO[side][suf] + sgn * math.radians(deg)


def sim_to_real(side, suf, q):
    real = next(r for r, (s, _) in MAP.items() if s == suf)
    return real, MAP[real][1] * math.degrees(q - SIM_ZERO[side][suf])


SIT = {}                                             # --sit：坐着的腿（模型关节 → rad），站着为空
SIT_POSE = {"L_hip_pitch": -90.0, "R_hip_pitch": -90.0, "L_knee": 90.0, "R_knee": 90.0}   # °：大腿水平朝前、小腿垂下


class SimArms:
    """把实机角度（°）写进模型 qpos。"""

    def __init__(self, m):
        self.m, self.d = m, mujoco.MjData(m)
        self.qadr, self.rng = {}, {}
        for s in "LR":
            for real, (suf, _) in MAP.items():
                j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{s}_{suf}")
                self.qadr[(s, real)] = m.jnt_qposadr[j]
                self.rng[(s, real)] = m.jnt_range[j].copy()
        self.clamped = set()

    def set_pose(self, deg: dict):
        """deg：{(侧, 实机关节): 角度°}；没给的关节停在零位。"""
        self.d.qpos[:] = self.m.qpos0
        for name, q in SIT.items():
            self.d.qpos[self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, name)]] = q
        for s in "LR":
            for real in MAP:
                q = real_to_sim(s, real, deg.get((s, real), 0.0))
                lo, hi = self.rng[(s, real)]
                if q < lo - 1e-6 or q > hi + 1e-6:
                    self.clamped.add((s, real))
                    q = min(max(q, lo), hi)
                self.d.qpos[self.qadr[(s, real)]] = q
        mujoco.mj_kinematics(self.m, self.d)


def _mesh_points(m, g, spacing):
    """外观网格 g 的表面点（所在 body 坐标系）：顶点 + 面中心 + 大三角形上的随机点，按 spacing 体素抽稀。"""
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float)
    f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    pts = [v, (a + b + c) / 3]
    big = np.nonzero(area > spacing * spacing)[0]
    if len(big):
        n = np.minimum((area[big] / (0.5 * spacing * spacing)).astype(int), 200)
        idx = np.repeat(big, n)
        rng = np.random.default_rng(0)
        r1, r2 = rng.random(len(idx)), rng.random(len(idx))
        flip = r1 + r2 > 1
        r1[flip], r2[flip] = 1 - r1[flip], 1 - r2[flip]
        pts.append(a[idx] + r1[:, None] * (b[idx] - a[idx]) + r2[:, None] * (c[idx] - a[idx]))
    p = np.concatenate(pts)
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, m.geom_quat[g])
    p = p @ rot.reshape(3, 3).T + m.geom_pos[g]
    _, keep = np.unique(np.floor(p / spacing).astype(np.int64), axis=0, return_index=True)
    return p[np.sort(keep)]


class Clearance:
    """手臂外壳（大臂远端、小臂、手、手指）离 身体/头/腿（不动）和 另一只手臂 的最近距离。"""

    def __init__(self, m, d, sides):
        self.m, self.d, self.sides = m, d, sides
        body = lambda g: m.body(m.geom_bodyid[g]).name  # noqa: E731
        vis = [g for g in range(m.ngeom) if m.geom_group[g] == 1 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]

        def arm_part(name):
            if name[:2] not in ("L_", "R_"):
                return None
            rest = name[2:]
            if rest in ARM_CHAIN:
                return rest
            if rest.startswith(FINGERS):
                return "finger"
            return None
        # 不动的部分（身体、头、腿；只有手臂在动）：世界坐标一次建树
        mujoco.mj_kinematics(m, d)
        st_pts, st_body = [], []
        for g in vis:
            if arm_part(body(g)) is None:
                p = _mesh_points(m, g, 0.0015)
                b = m.geom_bodyid[g]
                st_pts.append(p @ d.xmat[b].reshape(3, 3).T + d.xpos[b])
                st_body += [body(g)] * len(p)
        self.static = cKDTree(np.concatenate(st_pts))
        self.static_body = np.array(st_body)
        # 手臂：每侧 探测点（按部件）+ 整只手臂的点（给另一只手臂查）
        self.probe, self.whole = {s: [] for s in "LR"}, {s: [] for s in "LR"}
        for g in vis:
            part = arm_part(body(g))
            if part is None:
                continue
            s, b = body(g)[0], m.geom_bodyid[g]
            p = _mesh_points(m, g, 0.002)
            self.whole[s].append((b, p[::2]))
            if part in PROBE or part == "finger":
                if part == "upper_arm":
                    p = p[np.linalg.norm(p, axis=1) > UA_SKIP_M]
                self.probe[s].append((b, "finger" if part == "finger" else part, p))
        self.base = None

    @staticmethod
    def _world(d, items):
        return np.concatenate([p @ d.xmat[b].reshape(3, 3).T + d.xpos[b] for b, *_, p in items])

    def measure(self):
        """当前姿态：{(侧, 部件, 对象): 最近距离 m}，对象 = 身体部位名 或 '另一只手'。"""
        out = {}
        for s in self.sides:
            labels = np.concatenate([[part] * len(p) for _, part, p in self.probe[s]])
            pw = self._world(self.d, self.probe[s])
            dist, idx = self.static.query(pw, distance_upper_bound=0.05, workers=-1)
            for part in np.unique(labels):
                k = labels == part
                j = int(np.argmin(dist[k]))
                if np.isfinite(dist[k][j]):
                    tgt = self.static_body[idx[k][j]]
                    out[(s, part, _region(tgt))] = float(dist[k][j])
            o = "R" if s == "L" else "L"
            if o in self.sides and s == "L":                  # 两只都动：左手的探测点对右手整只手臂（只算一次）
                tree = cKDTree(self._world(self.d, self.whole[o]))
                dd, _ = tree.query(pw, distance_upper_bound=0.05, workers=-1)
                for part in np.unique(labels):
                    v = float(dd[labels == part].min())
                    if np.isfinite(v):
                        out[(s, part, "另一只手")] = v
                tree = cKDTree(self._world(self.d, self.whole[s]))
                ow = self._world(self.d, self.probe[o])
                dd, _ = tree.query(ow, distance_upper_bound=0.05, workers=-1)
                olab = np.concatenate([[part] * len(p) for _, part, p in self.probe[o]])
                for part in np.unique(olab):
                    v = float(dd[olab == part].min())
                    if np.isfinite(v):
                        out[(o, part, "另一只手")] = min(v, out.get((o, part, "另一只手"), 1.0))
        return out


def _region(body):
    if body.startswith(("head", "neck")):
        return "头"
    if any(k in body for k in ("thigh", "shin", "foot", "ankle", "hip_cross", "yaw_link")):
        return "腿"
    return "身体"


def hw_check(script, arm):
    """按 show_random.check_arm2 的实机规则（大臂负载、手压大腿、举过水平、第四只肩俯仰/滚转、肘负载）逐只查；用快速编排的门槛。"""
    import show_random as sr
    data = json.loads(Path(script).read_text(encoding="utf-8"))
    arms = at.DUAL_ARMS.get(arm, (arm,))
    if "traj" in data:                               # 连续轨迹：规则已在 csv_to_show.py --traj 里逐点复查
        return [(x, "连续轨迹（规则见 csv_to_show.py --traj 的轨迹复查）") for x in arms]
    res = []
    with tempfile.TemporaryDirectory() as tmp:
        for x in arms:
            if len(arms) > 1:
                pre = f"a{x}_"
                one = {"title": data.get("title", ""), "accel": {k[len(pre):]: v for k, v in data.get("accel", {}).items() if k.startswith(pre)},
                       "steps": [dict(st, joint=st["joint"][len(pre):]) for st in data["steps"] if st["joint"].startswith(pre)]}
                if not one["steps"]:                 # 这只手臂整段不动（停在回零位置）
                    res.append((x, "不动，停在回零位置"))
                    continue
                p = Path(tmp) / f"arm{x}.json"
                p.write_text(json.dumps(one, ensure_ascii=False), encoding="utf-8")
            else:
                p = Path(script)
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                sr.check_arm2(p, sr.ROLL_BODY2_FAST, sr.PITCH_BODY2_FAST, x, k_warn=0.1)
            txt = buf.getvalue().strip().replace("——换个种子", "")
            res.append((x, txt))
    return res


def load(script, arm):
    if arm in at.DUAL_ARMS:
        arms = at.DUAL_ARMS[arm]
        joints = proto.load_arms({x: HERE.parent / "config" / f"arm{x}" / "joints.csv" for x in arms})
    else:
        arms = (arm,)
        joints = proto.load_joints(HERE.parent / "config" / f"arm{arm}" / "joints.csv")
    title, steps = at.load_show(script, joints, 400.0)
    side_of = {j.name: (SIDE[str(getattr(j, "arm", None) or arm)], j.base_name) for j in joints}
    return title, steps, joints, side_of, [SIDE[x] for x in arms]


def sample(steps, joints, fps):
    """和实机一样用 Timeline（连续轨迹编排用 TrajLine）采样参考轨迹，编排走完停 SHOW_DWELL 再 30°/s 回零；返回 时间、{关节名: 角度数组}、说明。"""
    used = [j for j in joints if any(s.joint.name == j.name for s in steps)]
    home = {j.name: at.home_deg(j) for j in used}
    tl = at.TrajLine(at.SHOW_TRAJ, {j.name: j for j in joints}, "sim") if at.SHOW_TRAJ else at.Timeline(steps, "sim")
    refs = {j.reply_id: home[j.name] for j in used}
    tl.start(0.0, refs)
    ts, rows, t_done, back, t_back, i = [], [], None, None, None, 0
    pos = dict(refs)
    while True:
        t = i / fps
        if t_done is None:
            out, done = tl.sample(t, refs)
            pos = {j.reply_id: out.get(j.reply_id, (tl.cur.get(j.reply_id, home[j.name]), 0.0))[0] for j in used}
            if done:
                t_done = t
        elif t >= t_done + SHOW_DWELL:              # 和实机一样以 30°/s、加速度 200 一起回零（不同步）
            if back is None:
                back = [at.Move(j.reply_id, home[j.name], 30.0, 200.0, smooth=True) for j in used]
                for mv in back:
                    mv.start(t, dict(pos))
                    mv.fin = False
            for mv in back:
                if not mv.fin:
                    o, dn = mv.sample(t, pos)
                    pos[mv.rid] = o[mv.rid][0]
                    mv.fin = dn
            if all(mv.fin for mv in back):
                t_back = t if t_back is None else t_back
                if t > t_back + 0.4:
                    break
        ts.append(t)
        rows.append([pos[j.reply_id] for j in used])
        i += 1
    arr = np.array(rows)
    ang = {j.name: arr[:, k] for k, j in enumerate(used)}
    notes = [(t0, st.note) for t0, st in tl.log if st.note]
    if t_done is not None:
        notes.append((t_done + SHOW_DWELL, "编排结束，回到零点（实机 30°/s）"))
    return np.array(ts), ang, notes


def camera(az, el, dist, lookat):
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.azimuth, c.elevation, c.distance = az, el, dist
    c.lookat[:] = lookat
    return c


LOOK = [0.0, 0.0, 0.09]
CAMS = {"斜前方": (148, -10, 0.62), "正前方": (180, -6, 0.64), "侧面（右）": (270, -5, 0.64)}


def check_clearance(sim, clr, ts, pose_at):
    """逐帧量间距；返回 [(开始, 结束, 说明, 最近 mm)] 和每帧是否太近。"""
    sim.set_pose(pose_at(0))
    base = clr.measure()
    hits, flag = {}, np.zeros(len(ts), bool)
    worst = (1.0, None)
    for i in range(len(ts)):
        sim.set_pose(pose_at(i))
        for key, v in clr.measure().items():
            if v < worst[0]:
                worst = (v, key)
            if v * 1000 < CLEAR_MM and v < base.get(key, 1.0) - 0.002:
                h = hits.setdefault(key, [ts[i], ts[i], v])
                h[1], h[2] = ts[i], min(h[2], v)
                flag[i] = True
    out = [(t0, t1, f"{SIDE_LABEL[s]}{PROBE_LABEL[p]} 离{tgt}", v * 1000) for (s, p, tgt), (t0, t1, v) in hits.items()]
    return sorted(out), flag, worst


def parse_pose(text, arm):
    """'a2_shoulder_roll=40,a4_elbow=60'（--arm 24）或 'shoulder_roll=40'（单只）→ {(侧, 实机关节): 角度}。"""
    out = {}
    for item in filter(None, (x.strip() for x in text.split(","))):
        k, v = item.split("=")
        k = k.strip()
        if arm in at.DUAL_ARMS:
            side, real = SIDE[k[1]], k[3:]
        else:
            side, real = SIDE[arm], k
        if real not in MAP:
            raise SystemExit(f"关节名 {k} 不对（{', '.join(MAP)}，两只手臂时加 a2_ / a4_ 前缀）")
        out[(side, real)] = float(v)
    return out


def pose_mode(a):
    m = build_model()
    sim = SimArms(m)
    if a.sim:
        deg = {}
        for item in filter(None, (x.strip() for x in a.sim.split(","))):
            k, v = item.split("=")
            side, suf = k.strip()[0], k.strip()[2:]
            real, d = sim_to_real(side, suf, float(v))
            deg[(side, real)] = d
    else:
        deg = parse_pose(a.pose, a.arm)
    sim.set_pose(deg)
    print("实机角度（°）                模型关节滑块（rad）")
    for s in ("R", "L"):
        for real in ORDER:
            suf = MAP[real][0]
            q = sim.d.qpos[sim.qadr[(s, real)]]
            name = f"a{ARM_OF[s]}_{real}" if a.arm in at.DUAL_ARMS or a.sim else real
            mark = "  ← 模型限位截断" if (s, real) in sim.clamped else ""
            print(f"  {SIDE_LABEL[s]} {LABEL[real]:　<3s} {name:20s} {deg.get((s, real), 0.0):+7.1f}    {s}_{suf:14s} {q:+.4f}{mark}")
    clr = Clearance(m, sim.d, ["L", "R"])
    sim.set_pose({})
    base = clr.measure()
    sim.set_pose(deg)
    near = [(v, k) for k, v in clr.measure().items() if v * 1000 < CLEAR_MM and v < base.get(k, 1.0) - 0.002]
    for v, (s, p, tgt) in sorted(near):
        print(f"  太近：{SIDE_LABEL[s]}{PROBE_LABEL[p]} 离{tgt} {v * 1000:.1f} mm")
    if not near:
        print(f"  外壳间距都 ≥ {CLEAR_MM:g} mm（或不比垂手时近）")
    now = clr.measure()
    moved = {sd for (sd, _) in deg}
    close = sorted((v, k) for k, v in now.items() if k[0] in moved)[:3]
    print("  最近的三处：" + "、".join(f"{SIDE_LABEL[sd]}{PROBE_LABEL[pp]} 离{tg} {v * 1000:.0f} mm" for v, (sd, pp, tg) in close))
    rnd = mujoco.Renderer(m, height=H, width=W)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[1] = 1
    font = ImageFont.truetype(FONT, 22)
    ims = []
    for lab, (az, el, dist) in CAMS.items():
        rnd.update_scene(sim.d, camera=camera(az, el, dist, LOOK), scene_option=opt)
        im = Image.fromarray(rnd.render())
        ImageDraw.Draw(im).text((12, 8), lab, font=font, fill=(235, 235, 235))
        ims.append(im)
    out = Path(a.out) if a.out else HERE / "videos" / "pose.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.concatenate([np.asarray(x) for x in ims], axis=1)).save(out)
    print(f"  图：{out}")
    if a.view:
        import time
        from mujoco import viewer as mjviewer
        with mjviewer.launch_passive(m, sim.d) as v:
            while v.is_running():
                v.sync()
                time.sleep(0.03)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("script", nargs="?")
    ap.add_argument("--arm", choices=["2", "4", "24"], default="24")
    ap.add_argument("--out", help="视频/图片路径（默认 sim/videos/<编排名>.mp4 或 pose.png）")
    ap.add_argument("--sheet", action="store_true", help="另存关键帧拼图")
    ap.add_argument("--no-video", action="store_true", help="只做检查、不渲染")
    ap.add_argument("--pose", help="实机角度 → 模型：'a2_shoulder_roll=40,a4_elbow=60'（单只手臂不加前缀）")
    ap.add_argument("--sim", help="模型滑块值 → 实机角度：'R_shoulder_pitch=-0.7,L_elbow=1.05'")
    ap.add_argument("--view", action="store_true", help="--pose/--sim 时另开 MuJoCo 窗口")
    ap.add_argument("--sit", action="store_true", help="机器人坐着（大腿水平朝前、小腿垂下），查手臂碰大腿")
    a = ap.parse_args()
    if a.sit:
        SIT.update({k: math.radians(v) for k, v in SIT_POSE.items()})
    if a.pose or a.sim:
        return pose_mode(a)
    if not a.script:
        raise SystemExit("要给编排文件，或用 --pose / --sim")

    title, steps, joints, side_of, sides = load(a.script, a.arm)
    ts, ang, notes = sample(steps, joints, FPS)
    print(f"编排「{title}」：{len(steps)} 步，{ts[-1]:.1f} s")
    raw = json.loads(Path(a.script).read_text(encoding="utf-8"))
    a2_map = bool(raw.get("a2_pitch_map") or "arm2map_" in raw.get("说明", ""))

    def to_true(angs):
        """第二只肩俯仰写的是读数（to_hw / show_merge --a2-pitch-map 换算过）：按 pitch_map 换回真实角度再画、再查间距。"""
        if a2_map:
            import show_merge as sm
            phys, read, _, _ = sm.a2_pitch_tables()
            for n in angs:
                if side_of[n] == ("R", "shoulder_pitch"):
                    angs[n] = np.array([sm.interp(v, read, phys) for v in angs[n]])
        return angs
    ang = to_true(ang)
    if a2_map:
        print("  第二只肩俯仰是读数，按 config/arm2/pitch_map.json 换回真实角度画；画面角上的数也是真实角度")
    for st in steps:
        j = st.joint
        if j.min_deg is not None and not (j.min_deg + at.LIMIT_MARGIN_DEG <= st.to <= j.max_deg - at.LIMIT_MARGIN_DEG):
            print(f"  注意：{j.name} → {st.to:+g}° 超出实机允许范围 {j.min_deg + at.LIMIT_MARGIN_DEG:+g}..{j.max_deg - at.LIMIT_MARGIN_DEG:+g}°")

    m = build_model()
    sim = SimArms(m)
    clr = Clearance(m, sim.d, sides)
    tc, angc, _ = sample(steps, joints, CHECK_HZ)
    angc = to_true(angc)
    hits, _, worst = check_clearance(sim, clr, tc, lambda i: {side_of[n]: v[i] for n, v in angc.items()})
    if hits:
        print(f"  外壳太近（< {CLEAR_MM:g} mm）：")
        for t0, t1, what, mm in hits:
            print(f"    {t0:5.2f}～{t1:5.2f}s  {what} 最近 {mm:.1f} mm")
    else:
        print(f"  外壳间距：都 ≥ {CLEAR_MM:g} mm（垂手开始时本来就近的不算）")
    for x, txt in hw_check(a.script, a.arm):
        bad = "!!!" in txt
        lines = [ln for ln in txt.splitlines() if ln.strip()]
        print(f"  实机规则（{SIDE_LABEL[SIDE[x]]}）：" + ("有问题 → " if bad else "OK" + ("：" if lines else "")) + "；".join(lines))
    if sim.clamped:
        print("  注意：模型关节限位截断了 " + "、".join(f"{SIDE_LABEL[s]}{LABEL[r]}" for s, r in sorted(sim.clamped)))
    if a.no_video:
        return

    out = Path(a.out) if a.out else HERE / "videos" / f"{Path(a.script).stem}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    rnd = mujoco.Renderer(m, height=H, width=W)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[1] = 1                                   # 只画外观网格（group 1），不画碰撞几何
    cams = [camera(*CAMS["斜前方"], LOOK), camera(*CAMS["正前方"], LOOK)]
    f_big, f_mid, f_small = (ImageFont.truetype(FONT, s) for s in (26, 20, 16))
    frames_for_sheet = []
    sheet_ts = np.linspace(0, ts[-1], 10)[1:-1]
    wr = imageio.get_writer(out, fps=FPS, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for i, t in enumerate(ts):
        pz = {side_of[n]: v[i] for n, v in ang.items()}
        sim.set_pose(pz)
        views = []
        for c in cams:
            rnd.update_scene(sim.d, camera=c, scene_option=opt)
            views.append(rnd.render())
        img = Image.fromarray(np.concatenate(views, axis=1))
        dr = ImageDraw.Draw(img)
        dr.rectangle([0, 0, 2 * W, 44], fill=(10, 12, 16))
        dr.text((14, 8), title, font=f_big, fill=(235, 235, 235))
        dr.text((2 * W - 120, 10), f"{t:5.1f} s", font=f_big, fill=(200, 200, 200))
        cur = [nt for t0, nt in notes if t0 <= t + 1e-9]
        if cur:
            dr.rectangle([0, H - 40, 2 * W, H], fill=(10, 12, 16))
            dr.text((14, H - 34), cur[-1], font=f_mid, fill=(250, 220, 120))
        for k, s in enumerate(("R", "L")):          # 左栏右手、右栏左手（面对机器人看时右手在画面左边）
            if s not in sides:
                continue
            x = 12 if k == 0 else 2 * W - 160
            dr.text((x, 54), SIDE_LABEL[s], font=f_mid, fill=(170, 210, 255))
            for r, b in enumerate(ORDER):            # 编排没用到的关节停在 0（模型零位）
                dr.text((x, 80 + 20 * r), f"{LABEL[b]:　<3s} {pz.get((s, b), 0.0):+6.1f}°", font=f_small, fill=(215, 215, 215))
        if any(t0 <= t <= t1 for t0, t1, _, _ in hits):
            dr.text((W - 50, 54), "太近!", font=f_big, fill=(255, 90, 80))
        wr.append_data(np.asarray(img))
        if a.sheet and any(abs(t - st) < 0.5 / FPS for st in sheet_ts):
            frames_for_sheet.append((t, views[0]))
    wr.close()
    print(f"  视频：{out}")

    if a.sheet and frames_for_sheet:
        cols, sw, sh = 4, W // 2, H // 2
        rows = math.ceil(len(frames_for_sheet) / cols)
        sheet = Image.new("RGB", (cols * sw, rows * sh + 40), (10, 12, 16))
        dr = ImageDraw.Draw(sheet)
        dr.text((10, 6), title, font=f_mid, fill=(235, 235, 235))
        for n, (t, v) in enumerate(frames_for_sheet):
            im = Image.fromarray(v).resize((sw, sh))
            ImageDraw.Draw(im).text((8, 6), f"{t:.1f} s", font=f_small, fill=(255, 230, 140))
            sheet.paste(im, ((n % cols) * sw, 40 + (n // cols) * sh))
        p = out.with_name(out.stem + "_sheet.png")
        sheet.save(p)
        print(f"  拼图：{p}")


if __name__ == "__main__":
    main()
