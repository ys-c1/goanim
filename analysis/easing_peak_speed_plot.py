#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""为 artifacts/easing_peak_speed.md 画两张图（共享结论，不做双轴）。

左：三组缓动的导数 f'(u) 曲线与角速度上限折算线 K（Δθ=90°, T=1s, ω_max=120°/s → K=4/3）。
右：对称族峰值导数 M(a)=1/(1-a) 随 a 的变化，标出临界 a*=0.25 与三组位置。

配色取 dataviz 参考调色板的前三槽（已用 validate_palette.js --pairs all 校验通过）；
仓库现有 ease 用灰色虚线（参考线，不计作一个系列），上限用 status critical 并配文字标签。
"""
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

# 中文字体：Artifacts/report 都是中文标签，缺字体时字形会丢。
_CJK_PATH = "/home/ys/.local/share/fonts/NotoSansCJKsc-Regular.ttf"
_CJK = None
if os.path.exists(_CJK_PATH):
    # 直接注册字体文件：matplotlib 的字体缓存里可能还没有这个用户字体。
    font_manager.fontManager.addfont(_CJK_PATH)
    _CJK = font_manager.FontProperties(fname=_CJK_PATH).get_name()
if _CJK:
    plt.rcParams["font.sans-serif"] = [_CJK, "DejaVu Sans"]
    plt.rcParams["font.family"] = "sans-serif"
plt.rcParams["axes.unicode_minus"] = False

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ART = os.path.join(ROOT, "artifacts")

SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK2 = "#52514e"
MUTED = "#8a8983"
GRID = "#e6e5e1"

SERIES = [
    ("G1  a=0.10  峰值 100.0°/s  合格", "#2a78d6"),
    ("G2  a=0.25  峰值 120.0°/s  临界", "#eb6834"),
    ("G3  a=0.40  峰值 150.0°/s  超限", "#1baf7a"),
]
CRITICAL = "#d03b3b"


def bez(x1, y1, x2, y2, s):
    m = 1 - s
    return (3*m*m*s*x1 + 3*m*s*s*x2 + s**3,
            3*m*m*s*y1 + 3*m*s*s*y2 + s**3)


def ease_curve(a, u, n=2000):
    """把 u 网格映到 f(u)，并在细分参数上求导给出 f'(u)。"""
    lo, hi = 0.0, 1.0
    for _ in range(100):
        s = 0.5 * (lo + hi)
        x, _ = bez(a, 0, 1 - a, 1, s)
        if x < u:
            lo = s
        else:
            hi = s
    s = 0.5 * (lo + hi)
    _, y = bez(a, 0, 1 - a, 1, s)
    return y


def fprime_curve(a, u, h=1e-5):
    lo = max(0.0, u - h)
    hi = min(1.0, u + h)
    return (ease_curve(a, hi) - ease_curve(a, lo)) / (hi - lo)


def main():
    theta, T, wmax = 90.0, 1.0, 120.0
    K = wmax * T / theta
    a_crit = 1.0 - 1.0 / K

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.4, 5.0), dpi=160)
    for ax in (ax1, ax2):
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(GRID)
        ax.tick_params(colors=INK2, labelsize=9)

    # ---------------- 左图：导曲线 ----------------
    u = [i / 600.0 for i in range(601)]
    handles = []
    for (label, color), a in zip(SERIES, (0.10, 0.25, 0.40)):
        w = [theta / T * fprime_curve(a, x) for x in u]
        (ln,) = ax1.plot(u, w, color=color, linewidth=2.0, solid_capstyle="round")
        handles.append((ln, label))

    # 仓库现有 ease（smoothstep）
    a_repo = 1.0 / 3.0
    w_repo = [theta / T * fprime_curve(a_repo, x) for x in u]
    (ln_repo,) = ax1.plot(u, w_repo, color=MUTED, linewidth=2.0,
                          linestyle=(0, (4, 3)))
    handles.append((ln_repo, "现有 ease()  a=1/3  峰值 135.0°/s  超限"))

    ax1.axhline(wmax, color=CRITICAL, linewidth=2.0, linestyle=(0, (5, 3)))
    ax1.annotate(f"上限 ω_max = {wmax:.0f}°/s", xy=(0.02, wmax),
                 xytext=(0, 6), textcoords="offset points",
                 color=CRITICAL, fontsize=9)

    ax1.set_xlim(0, 1)
    ax1.set_ylim(80, 182)
    ax1.set_xlabel("归一化时间 u = t/T", color=INK2, fontsize=10)
    ax1.set_ylabel("角速度 ω(u)  [度/秒]", color=INK2, fontsize=10)
    ax1.set_title("缓动导数 × Δθ/T：三组峰值与上限",
                  color=INK, fontsize=11, loc="left", pad=10)
    leg = ax1.legend([h[0] for h in handles], [h[1] for h in handles],
                     loc="upper center", frameon=False, fontsize=9,
                     labelcolor=INK, handlelength=2.6, borderaxespad=0.2,
                     ncol=1)

    # ---------------- 右图：M(a) 与临界位置 ----------------
    a_grid = [i / 1000.0 * 0.62 for i in range(1001)]
    M = [1.0 / (1.0 - a) for a in a_grid]
    ax2.plot(a_grid, M, color=INK2, linewidth=2.0)
    ax2.axhline(K, color=CRITICAL, linewidth=2.0, linestyle=(0, (5, 3)))
    ax2.annotate(f"K = ω_max·T/Δθ = {K:.3f}", xy=(0.02, K),
                 xytext=(0, 7), textcoords="offset points",
                 color=CRITICAL, fontsize=9, va="bottom")

    ax2.axvline(a_crit, color=MUTED, linewidth=1.2)
    ax2.plot([a_crit], [K], marker="o", markersize=8, color=INK,
             markeredgecolor=SURFACE, markeredgewidth=2, zorder=5)
    ax2.annotate(f"临界 a* = {a_crit:.2f}\nP1*=({a_crit:.2f},0)  P2*=({1-a_crit:.2f},1)",
                 xy=(a_crit, K), xytext=(16, -34), textcoords="offset points",
                 color=INK, fontsize=9, ha="left")

    for (label, color), a in zip(SERIES, (0.10, 0.25, 0.40)):
        Ma = 1.0 / (1.0 - a)
        ax2.plot([a], [Ma], marker="o", markersize=8, color=color,
                 markeredgecolor=SURFACE, markeredgewidth=2, zorder=5)
    ax2.annotate("a=0.10", xy=(0.10, 1.111), xytext=(-4, -20),
                 textcoords="offset points", color=INK, fontsize=9, ha="center")
    ax2.annotate("G2  a=0.25  (临界)", xy=(0.25, K), xytext=(-10, -22),
                 textcoords="offset points", color=INK, fontsize=9, ha="right")
    ax2.annotate("G3  a=0.40\n(超限)", xy=(0.40, 1.6667), xytext=(0, 14),
                 textcoords="offset points", color=INK, fontsize=9, ha="center")

    ax2.fill_between(a_grid, [K] * len(a_grid), M, where=[m > K for m in M],
                     color=CRITICAL, alpha=0.10, linewidth=0)
    ax2.annotate("超限区  M > K", xy=(0.44, 2.42), color=CRITICAL, fontsize=9)
    ax2.annotate("可行区  M ≤ K", xy=(0.03, 1.60), color=INK2, fontsize=9)

    ax2.set_xlim(0, 0.62)
    ax2.set_ylim(0.9, 2.78)
    ax2.set_xlabel("控制点参数 a  （P1=(a,0)，P2=(1-a,1)）", color=INK2, fontsize=10)
    ax2.set_ylabel("峰值导数 M = max f′", color=INK2, fontsize=10)
    ax2.set_title("控制点越靠端点，M 越低；穿越点即临界",
                  color=INK, fontsize=11, loc="left", pad=10)

    fig.patch.set_facecolor(SURFACE)
    fig.tight_layout(pad=1.6)
    out = os.path.join(ART, "easing_peak_speed.png")
    fig.savefig(out, facecolor=SURFACE)
    print("wrote", out)


if __name__ == "__main__":
    main()
