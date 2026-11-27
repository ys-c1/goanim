# -*- coding: utf-8 -*-
"""根运动收缩系数的约束分析。

模型（单位：格）：
  每帧根位移 d，收缩系数 k ∈ [0,1] 表示实际保留的位移比例，实际位移 k·d。
  坡度 m = tanθ，地面沿水平方向每格下降 m。角色不随坡面下沉时，
  穿透深度 p(k) = m·d·k（线性，k=0 时无位移、无穿透）。
  位移损失 L(k) = d − k·d = d(1−k)。
  容差 τ = 0.5 格，约束 p(k) ≤ τ。

输出：
  1) k 扫描表（三组，逐 k 的 p 与 L）
  2) 最优 k*、分段点坡度
  3) 两张图：拉扯关系小倍图、坡度分段曲线
"""
import csv
import math
import pathlib
import site

# 在 -E -s 隔离模式下，用户 site-packages 不在默认路径；进程内显式加载。
site.addsitedir(str(pathlib.Path.home() / ".local/lib/python3.14/site-packages"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

# 隔离模式下字体发现不可用，直接按文件路径注册。
_FONT = pathlib.Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.ttf"
font_manager.fontManager.addfont(str(_FONT))
_CJK = font_manager.FontProperties(fname=str(_FONT)).get_name()

plt.rcParams["font.sans-serif"] = [_CJK]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.size"] = 11

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT = ROOT / "artifacts"
FIG = OUT / "figures"
TBL = OUT / "tables"
FIG.mkdir(parents=True, exist_ok=True)
TBL.mkdir(parents=True, exist_ok=True)

TAU = 0.5                      # 穿透容差（格）
SLOPE = math.tan(math.radians(30.0))   # 工作坡度 m = tan30°
GROUPS = [("A", 1.0), ("B", 2.0), ("C", 4.0)]   # 三组根位移（格/帧）
COLORS = {"A": "#2a78d6", "B": "#eb6834", "C": "#1baf7a"}
KS = [0.0, 0.25, 0.5, 0.75, 1.0]


def penetration(d, k, m):
    return m * d * k


def loss(d, k):
    return d * (1.0 - k)


def k_star(d, m):
    """约束 min L(k) s.t. p(k) <= τ, 0<=k<=1 的闭式解。"""
    return min(1.0, TAU / (m * d))


def m_break(d):
    """分段点坡度：m_b = τ/d。"""
    return TAU / d


# ---------- 1. k 扫描表 ----------
rows = []
for name, d in GROUPS:
    for k in KS:
        rows.append({
            "group": name,
            "d": d,
            "k": k,
            "penetration": round(penetration(d, k, SLOPE), 6),
            "loss": round(loss(d, k), 6),
        })
with open(TBL / "k_sweep.csv", "w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=["group", "d", "k", "penetration", "loss"])
    w.writeheader()
    w.writerows(rows)

# ---------- 2. 最优解与分段点 ----------
opt = []
for name, d in GROUPS:
    ks = k_star(d, SLOPE)
    mb = m_break(d)
    opt.append({
        "group": name,
        "d": d,
        "m_break": round(mb, 6),
        "theta_break_deg": round(math.degrees(math.atan(mb)), 4),
        "k_star": round(ks, 6),
        "p_star": round(penetration(d, ks, SLOPE), 6),
        "loss_star": round(loss(d, ks), 6),
        "active": SLOPE * d > TAU,
    })
with open(TBL / "optimum.csv", "w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(opt[0].keys()))
    w.writeheader()
    w.writerows(opt)

# 坡度扫描（分段曲线用）
m_grid = [i / 1000.0 for i in range(1, 801)]
with open(TBL / "slope_schedule.csv", "w", newline="", encoding="utf-8") as f:
    w = csv.writer(f)
    w.writerow(["m", "group", "k_star"])
    for m in m_grid:
        for name, d in GROUPS:
            w.writerow([round(m, 3), name, round(k_star(d, m), 6)])

# ---------- 3a. 图 1：穿透与损失的拉扯（小倍图，单轴） ----------
kk = [i / 200.0 for i in range(201)]
fig, (ax_p, ax_l) = plt.subplots(2, 1, figsize=(8.4, 7.2), sharex=True)

for name, d in GROUPS:
    c = COLORS[name]
    pv = [penetration(d, k, SLOPE) for k in kk]
    lv = [loss(d, k) for k in kk]
    ax_p.plot(kk, pv, color=c, lw=2, label=f"组 {name}（d={d:g} 格）")
    ax_l.plot(kk, lv, color=c, lw=2, label=f"组 {name}（d={d:g} 格）")
    ks = k_star(d, SLOPE)
    ax_p.scatter([ks], [penetration(d, ks, SLOPE)], s=64, color=c,
                 edgecolor="white", linewidth=1.5, zorder=5)
    ax_l.scatter([ks], [loss(d, ks)], s=64, color=c,
                 edgecolor="white", linewidth=1.5, zorder=5)
    ax_p.annotate(name, (1.0, penetration(d, 1.0, SLOPE)),
                  xytext=(6, 0), textcoords="offset points", va="center",
                  color=c, fontweight="bold")
    ax_l.annotate(name, (1.0, loss(d, 1.0)),
                  xytext=(6, 0), textcoords="offset points", va="center",
                  color=c, fontweight="bold")

ax_p.axhline(TAU, color="#52514e", lw=1.5, ls="--")
ax_p.annotate("容差 τ = 0.5 格", (0.02, TAU), xytext=(0, 6),
              textcoords="offset points", color="#52514e", fontsize=10)
ax_p.set_ylabel("穿透深度 p(k)（格）")
ax_p.set_title(f"穿透深度随 k 增大而增大（坡度 m = tan30° ≈ {SLOPE:.4f}）",
               fontsize=12, pad=10)
ax_l.set_ylabel("位移损失 L(k)（格）")
ax_l.set_xlabel("收缩系数 k（实际位移占根位移的保留比例）")
ax_l.set_title("位移损失随 k 增大而减小", fontsize=12, pad=10)
for ax in (ax_p, ax_l):
    ax.grid(color="#d8d7d2", lw=0.8)
    ax.set_axisbelow(True)
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)
ax_p.set_ylim(0, max(penetration(d, 1.0, SLOPE) for _, d in GROUPS) * 1.08)
ax_l.set_ylim(0, max(loss(d, 0.0) for _, d in GROUPS) * 1.08)
ax_l.set_xlim(0, 1.06)
fig.tight_layout()
fig.savefig(FIG / "fig1_tension.png", dpi=160, bbox_inches="tight")
plt.close(fig)

# ---------- 3b. 图 2：k* 随坡度分段，标出分段点 ----------
# 标注锚点（x 偏移格, y 偏移格），避免与曲线/图例碰撞。
ANNO_OFFSET = {"A": (-96, -52), "B": (10, -34), "C": (10, 10)}
fig, ax = plt.subplots(figsize=(8.4, 5.2))
for name, d in GROUPS:
    c = COLORS[name]
    ys = [k_star(d, m) for m in m_grid]
    ax.plot(m_grid, ys, color=c, lw=2, label=f"组 {name}（d={d:g} 格）")
    mb = m_break(d)
    ax.axvline(mb, color=c, lw=1.2, ls=":", alpha=0.8)
    ax.annotate(f"分段点 {name}：m_b={mb:.3f}，θ_b={math.degrees(math.atan(mb)):.2f}°",
                (mb, 1.0), xytext=ANNO_OFFSET[name],
                textcoords="offset points", color=c, fontsize=9.5)
    ks = k_star(d, SLOPE)
    ax.scatter([SLOPE], [ks], s=72, color=c, edgecolor="white",
               linewidth=1.5, zorder=5)

ax.axvline(SLOPE, color="#52514e", lw=1.2, ls="--", alpha=0.9)
ax.annotate(f"当前工作坡度 m={SLOPE:.3f}（θ=30°）",
            (SLOPE, 0.02), xytext=(8, 4), textcoords="offset points",
            color="#52514e", fontsize=9.5)
ax.annotate("", xy=(0.02, 0.97), xytext=(0.16, 0.97),
            arrowprops=dict(arrowstyle="->", color="#52514e", lw=1.2))
ax.text(0.09, 0.985, "平台区 k*=1（约束不激活）", color="#52514e",
        fontsize=9.5, ha="center", va="bottom")
ax.set_xlabel("坡度 m = tanθ")
ax.set_ylabel("最优收缩系数 k*")
ax.set_title("约束最优 k* 随坡度分段：平台区与边界区，分段点 m_b = τ/d",
             fontsize=12, pad=10)
ax.grid(color="#d8d7d2", lw=0.8)
ax.set_axisbelow(True)
for spine in ("top", "right"):
    ax.spines[spine].set_visible(False)
ax.set_xlim(0, 0.8)
ax.set_ylim(0, 1.12)
ax.legend(frameon=False, loc="upper right")
fig.tight_layout()
fig.savefig(FIG / "fig2_slope_schedule.png", dpi=160, bbox_inches="tight")
plt.close(fig)

# ---------- 控制台输出（报告引用） ----------
print(f"工作坡度 m = tan30 = {SLOPE:.6f}, 容差 τ = {TAU}")
print("\n[k 扫描] k, 组, 穿透(格), 损失(格)")
for r in rows:
    print(f"  {r['k']:.2f}  {r['group']}  p={r['penetration']:.4f}  L={r['loss']:.4f}")
print("\n[最优解]")
for r in opt:
    print(f"  组{r['group']} d={r['d']:g}  m_b={r['m_break']:.4f}"
          f" (θ_b={r['theta_break_deg']:.4f}°)  k*={r['k_star']:.6f}"
          f"  p*={r['p_star']:.6f}  L*={r['loss_star']:.6f}"
          f"  约束激活={r['active']}")
print(f"\n图与表输出至 {OUT}")
