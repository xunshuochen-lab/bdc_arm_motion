"""    python fit_hops.py           # 读 fit1_a2_elbow.pkl（extract_hops.py 生成）→ fit2_result.pkl，约 10 分钟

右手肘一跳的拟合（开环重放）：把记录里的估算输出喂给关节公式，从停住的位置算 260 ms，和实际位置比。

沿运动方向的坐标：x = (位置 − 停住的位置)·方向，d = 输出·方向。
  停住，到第 r 毫秒放开（每个事件自己挑 r；放开那一刻的输出 S 就是这一次的静摩擦水平）
  放开后：加速度 = a·( d − L(θ) − (S − L(θ))·exp(−v/ws) − b·v )，L(θ) = L0 + L1·(θ − θ中)
  v 回到 0 就又停住，d 再超过 S 才放开
全局参数：a、b、ws、延迟（输出比位置晚多少 ms），往上 / 往下各一组 L0、L1。
"""
import pickle, sys
from pathlib import Path
import numpy as np
from scipy.optimize import differential_evolution

HERE = Path(__file__).parent
ev = pickle.load(open(HERE / "fit1_a2_elbow.pkl", "rb"))
PRE, N = 60, 260
CAND = np.arange(PRE - 30, PRE + 6)          # 放开时刻候选（相对片段起点，ms）
TH_MID = {"sweep_chest": 96.0, "sweep_hello": 57.5}


def pack(L, pad=20):
    """事件 → 数组：X 实测位移（沿方向）、D 输出（沿方向，前后各多留 pad ms 以便挪延迟）、TH 实际角度。"""
    X = np.array([(e["P"] - e["ps"]) * e["dir"] for e in L])
    D = np.array([e["U"] * e["dir"] for e in L])
    TH = np.array([e["P"] for e in L])
    return X, D, TH


def simulate(D, TH0, a, b, ws, L0, L1, delay, th_mid, sdir):
    """D: (E, N) 输出；返回 (E, C, N) 位移。delay：整数 ms（输出往后挪）。"""
    E = D.shape[0]
    C = len(CAND)
    if delay > 0:
        Dd = np.concatenate([np.repeat(D[:, :1], delay, axis=1), D[:, :-delay]], axis=1)
    elif delay < 0:
        Dd = np.concatenate([D[:, -delay:], np.repeat(D[:, -1:], -delay, axis=1)], axis=1)
    else:
        Dd = D
    x = np.zeros((E, C))
    v = np.zeros((E, C))
    stuck = np.ones((E, C), bool)
    S = Dd[:, CAND]                                  # 每个候选放开时刻的输出 = 静摩擦水平
    out = np.zeros((E, C, N))
    dt = 0.001
    for k in range(N):
        d = Dd[:, k][:, None]
        rel = stuck & (((k == CAND)[None, :]) | ((k > CAND)[None, :] & (d > S + 1.0)))
        stuck = stuck & ~rel
        v = np.where(rel, 1.0, v)
        th = TH0[:, None] + sdir * x
        Lth = L0 + L1 * (th - th_mid)
        acc = a * (d - Lth - (S - Lth) * np.exp(-np.maximum(v, 0) / ws) - b * v)
        v_new = np.where(stuck, 0.0, v + acc * dt)
        stop = (~stuck) & (v_new <= 0)
        v = np.where(stop, 0.0, v_new)
        stuck = stuck | stop
        x = x + v * dt
        out[:, :, k] = x
    return out


def loss_events(X, sim):
    """每个事件取最贴的放开时刻；返回 (每个事件的均方根误差°, 选中的候选下标)。"""
    err = sim - X[:, None, :]
    e2 = np.minimum(err ** 2, 4.0 + 2.0 * (np.abs(err) - 2.0).clip(0))   # 大误差按线性算（Huber，2°）
    m = e2.mean(axis=2)
    ix = m.argmin(axis=1)
    return np.sqrt(m[np.arange(len(X)), ix]), ix


def make(L, th_mid):
    X, D, TH = pack(L)
    return dict(X=X[:, :N], D=D[:, :N], TH0=np.array([e["ps"] for e in L]), th_mid=th_mid, sdir=L[0]["dir"])


def total(p, sets, delay):
    a, b, ws = p[:3]
    tot, n = 0.0, 0
    for i, s in enumerate(sets):
        L0, L1 = p[3 + 2 * i], p[4 + 2 * i]
        r, _ = loss_events(s["X"], simulate(s["D"], s["TH0"], a, b, ws, L0, L1, delay, s["th_mid"], s["sdir"]))
        tot += (r ** 2).sum()
        n += len(r)
    return tot / n


if __name__ == "__main__":
    runs = sorted({e["rid"] for e in ev if e["script"].startswith("sweep_chest")})
    train_runs, test_runs = runs[:9], runs[9:]
    A_up = [e for e in ev if e["script"].startswith("sweep_chest") and e["dir"] == 1]
    A_dn = [e for e in ev if e["script"].startswith("sweep_chest") and e["dir"] == -1]
    tr = [make([e for e in A_up if e["rid"] in train_runs], 96.0), make([e for e in A_dn if e["rid"] in train_runs], 96.0)]
    te = [make([e for e in A_up if e["rid"] in test_runs], 96.0), make([e for e in A_dn if e["rid"] in test_runs], 96.0)]
    print("训练事件", [len(s["X"]) for s in tr], "检验事件", [len(s["X"]) for s in te], flush=True)
    bounds = [(2, 60), (0.2, 12), (1, 150), (800, 2600), (-30, 30), (-600, 900), (-30, 30)]
    best = None
    for delay in (0, 5, 10, 15):
        res = differential_evolution(total, bounds, args=(tr, delay), maxiter=40, popsize=10, tol=1e-4, seed=1, polish=False)
        print(f"延迟 {delay:3d} ms  训练均方误差 {res.fun:.4f}  检验 {total(res.x, te, delay):.4f}  参数 {np.round(res.x, 2)}", flush=True)
        if best is None or res.fun < best[0]:
            best = (res.fun, delay, res.x)
    pickle.dump(dict(delay=best[1], p=best[2], train_runs=train_runs, test_runs=test_runs), open(HERE / "fit2_result.pkl", "wb"))
    print("最好：延迟", best[1], "参数", np.round(best[2], 3))
