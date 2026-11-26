"""    python report_hops.py        # 读 fit2_result.pkl → 打印参数和检验表，存 fit_elbow_hops.png

拟合结果的检验和出图：每个事件的误差、一跳的大小（模型 / 实测）、静摩擦水平的分布；另一姿势（打招呼）只重拟合 L。"""
import pickle
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import fit_hops as fit2

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
HERE = Path(__file__).parent
OUT = HERE
res = pickle.load(open(HERE / "fit2_result.pkl", "rb"))
delay, p = res["delay"], res["p"]
a, b, ws = p[:3]
ev = fit2.ev
PRE, N = fit2.PRE, fit2.N


def run(L, L0, L1, th_mid):
    s = fit2.make(L, th_mid)
    sim = fit2.simulate(s["D"], s["TH0"], a, b, ws, L0, L1, delay, th_mid, s["sdir"])
    r, ix = fit2.loss_events(s["X"], sim)
    best = sim[np.arange(len(L)), ix]
    S = s["D"][np.arange(len(L)), np.clip(fit2.CAND[ix] - delay, 0, N - 1)]
    return s, best, r, S, fit2.CAND[ix]


def hop(x):
    """一跳 = 放开后到第一次停下（或窗口结束）走的角度；这里取越过 0.4° 之后 150 ms 内的最大位移。"""
    return x[:, PRE:PRE + 150].max(axis=1)


lines = []
figs = []
for name, sc, th_mid, i0 in (("胸前姿势 往上", "sweep_chest", 96.0, 3), ("胸前姿势 往下", "sweep_chest", 96.0, 5)):
    sdir = 1 if "上" in name else -1
    for part, runs in (("拟合用", res["train_runs"]), ("没用过", res["test_runs"])):
        L = [e for e in ev if e["script"].startswith(sc) and e["dir"] == sdir and e["rid"] in runs]
        s, best, r, S, rr = run(L, p[i0], p[i0 + 1], th_mid)
        hm, hs = hop(s["X"]), hop(best)
        Lth = p[i0] + p[i0 + 1] * (s["TH0"] - th_mid)
        lines.append(f"| {name} | {part} | {len(L)} | {np.median(r):.2f}° / {np.percentile(r, 90):.2f}° | {np.median(hm):.1f}° | {np.median(hs):.1f}° | {np.corrcoef(hm, hs)[0, 1]:.2f} | "
                     f"{np.median(np.abs(hs - hm)):.1f}° | {np.median(S * sdir):.0f}（{np.percentile(S * sdir, 10):.0f}～{np.percentile(S * sdir, 90):.0f}） | {np.median(Lth * sdir):.0f} | {np.median(S - Lth):.0f} |")
        figs.append((name + "（" + part + "）", s, best, r, sdir))

# 另一姿势：a、b、ws、延迟不变，只重拟合 L0、L1
for name, sdir in (("打招呼姿势 往上", 1), ("打招呼姿势 往下", -1)):
    L = [e for e in ev if e["script"].startswith("sweep_hello") and e["dir"] == sdir]
    s0 = fit2.make(L, 57.5)

    def f(q):
        sim = fit2.simulate(s0["D"], s0["TH0"], a, b, ws, q[0], q[1], delay, 57.5, sdir)
        r, _ = fit2.loss_events(s0["X"], sim)
        return (r ** 2).mean()
    q0 = [p[3] if sdir > 0 else p[5], 0.0]
    q = minimize(f, q0, method="Nelder-Mead", options=dict(xatol=2, fatol=1e-4, maxiter=200)).x
    s, best, r, S, rr = run(L, q[0], q[1], 57.5)
    hm, hs = hop(s["X"]), hop(best)
    Lth = q[0] + q[1] * (s["TH0"] - 57.5)
    lines.append(f"| {name} | 没用过（只重定 L） | {len(L)} | {np.median(r):.2f}° / {np.percentile(r, 90):.2f}° | {np.median(hm):.1f}° | {np.median(hs):.1f}° | {np.corrcoef(hm, hs)[0, 1]:.2f} | "
                 f"{np.median(np.abs(hs - hm)):.1f}° | {np.median(S * sdir):.0f}（{np.percentile(S * sdir, 10):.0f}～{np.percentile(S * sdir, 90):.0f}） | {np.median(Lth * sdir):.0f} | {np.median(S - Lth):.0f} |")
    figs.append((name + "（没用过）", s, best, r, sdir))
    print(name, "L0, L1 =", np.round(q, 1))

print(f"a = {a:.2f} °/s² 每 PWM，b = {b:.2f} PWM 每 °/s，ws = {ws:.1f} °/s，延迟 {delay} ms")
print("往上 L0, L1 =", np.round(p[3:5], 1), " 往下 L0, L1 =", np.round(p[5:7], 1))
print("| 片段 | 记录 | 次数 | 位置误差 中位 / 90% | 实测一跳 | 模型一跳 | 相关 | 一跳误差中位 | 脱开时输出 中位（10～90%） | 走着时的输出 | 差 |")
print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
print("\n".join(lines))

# 图：四组里各挑误差在中位附近的 3 个事件
fig, ax = plt.subplots(3, 4, figsize=(17, 9.5), sharex=True)
t = np.arange(N) - PRE
for c, k in enumerate((1, 3, 4, 5)):
    name, s, best, r, sdir = figs[k]
    order = np.argsort(r)
    for row, q in enumerate((0.25, 0.5, 0.8)):
        i = order[int(q * (len(order) - 1))]
        A = ax[row, c]
        A.plot(t, s["X"][i], "k", lw=1.6, label="真机")
        A.plot(t, best[i], "tab:red", lw=1.4, ls="--", label="模型")
        A.set_ylabel("位移 °")
        A2 = A.twinx()
        A2.plot(t, s["D"][i], color="tab:blue", lw=0.8, alpha=0.6)
        A2.set_ylabel("输出（沿运动方向）", color="tab:blue")
        A2.tick_params(axis="y", colors="tab:blue")
        A.set_title(f"{name}  误差 {r[i]:.2f}°", fontsize=9)
        A.grid(alpha=0.3)
        if row == 0 and c == 0:
            A.legend(fontsize=8, loc="upper left")
for A in ax[-1]:
    A.set_xlabel("ms（0 = 实测越过 0.4°）")
fig.suptitle(f"右手肘的一跳：真机（黑）和模型（红虚线），蓝线是当时的估算输出。a={a:.1f}、b={b:.2f}、ws={ws:.0f}°/s、延迟 {delay} ms", fontsize=11)
plt.tight_layout()
plt.savefig(OUT / "fit_elbow_hops.png", dpi=80)
print("图：", OUT / "fit_elbow_hops.png")
