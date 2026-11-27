#!/usr/bin/env python3
"""读取 lodanalysis 导出的 CSV，绘制屏幕误差与 LOD 切换距离对照图。

零项目依赖：只用 matplotlib + 标准库。运行：
    /home/ys/.lodvenv/bin/python scripts/plot_lod.py
输出 artifacts/lod/*.svg（矢量图）。
"""
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

# 显式注册系统里的中文字体，避免标签缺字。
_CJK = "/home/ys/.local/share/fonts/NotoSansCJKsc-Regular.ttf"
if os.path.exists(_CJK):
    font_manager.fontManager.addfont(_CJK)
    matplotlib.rcParams["font.family"] = "Noto Sans CJK SC"
matplotlib.rcParams["axes.unicode_minus"] = False

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "artifacts", "lod")

# 品牌中性的分类色板（蓝/橙/绿），三组 FOV 各一色。
FOV_COLOR = {30: "#2563eb", 60: "#ea580c", 90: "#16a34a"}
HEIGHT_MARKER = {1080: "o", 2160: "s"}


def read_sweep():
    rows = []
    with open(os.path.join(DATA, "sweep.csv"), newline="") as f:
        for r in csv.DictReader(f):
            rows.append({
                "fov": int(r["fov_deg"]),
                "h": int(r["height_px"]),
                "d": float(r["distance"]),
                "meas": float(r["measured_px"]),
                "para": float(r["paraxial_px"]),
                "ang": float(r["angle_px"]),
            })
    return rows


def read_switch():
    rows = []
    with open(os.path.join(DATA, "switch.csv"), newline="") as f:
        for r in csv.DictReader(f):
            rows.append({
                "fov": int(r["fov_deg"]),
                "h": int(r["height_px"]),
                "d_angle": float(r["d_angle"]),
                "d_para": float(r["d_paraxial"]),
                "d_meas": float(r["d_measured"]),
                "residual": float(r["residual_at_paraxial"]),
                "early": r["early_switch"],
            })
    return rows


def save(fig, name):
    for ext in ("svg", "png"):
        fig.savefig(os.path.join(DATA, f"{name}.{ext}"), dpi=140)
    plt.close(fig)


def plot_error_curves(rows):
    """误差-距离双对数曲线：实测 vs 近轴，三 FOV，固定 1080 档。"""
    fig, ax = plt.subplots(figsize=(8, 5.2))
    for fov in (30, 60, 90):
        sub = [r for r in rows if r["fov"] == fov and r["h"] == 1080]
        d = [r["d"] for r in sub]
        c = FOV_COLOR[fov]
        ax.loglog(d, [r["meas"] for r in sub], color=c, lw=2,
                  label=f"实测完整投影 F={fov}°")
        ax.loglog(d, [r["para"] for r in sub], color=c, lw=1.2, ls="--",
                  alpha=0.85, label=f"近轴一阶 F={fov}°")
    ax.axhline(1.0, color="#111827", lw=1, ls=":", alpha=0.7)
    ax.text(ax.get_xlim()[0], 1.25, "允许阈值 1 px", fontsize=9, color="#111827")
    ax.set_xlabel("相机到角色距离 d（世界单位）")
    ax.set_ylabel("屏幕空间像素误差（px）")
    ax.set_title("屏幕误差随距离单调下降（实线实测 / 虚线近轴，1080p）")
    ax.grid(True, which="both", alpha=0.25)
    ax.legend(fontsize=8, ncol=2, framealpha=0.9)
    fig.tight_layout()
    save(fig, "error_vs_distance")


def plot_switch_bars(sw):
    """切换距离分组柱状图：三 FOV × 两画幅，实测与近轴并列。"""
    fig, ax = plt.subplots(figsize=(8.5, 5.2))
    labels = [f"{fov}°\n{h}p" for fov in (30, 60, 90) for h in (1080, 2160)]
    x = range(len(labels))
    d_para = [r["d_para"] for r in sw]
    d_meas = [r["d_meas"] for r in sw]
    w = 0.38
    b1 = ax.bar([i - w/2 for i in x], d_para, w, label="近轴预测 d*",
                color="#9ca3af", edgecolor="#374151")
    b2 = ax.bar([i + w/2 for i in x], d_meas, w, label="实测 d*",
                color=[FOV_COLOR[r["fov"]] for r in sw], edgecolor="#111827")
    for i, r in enumerate(sw):
        flag = "  ⚠切早" if r["early"] == "YES" else ""
        ax.text(i + w/2, r["d_meas"], f'{r["residual"]*100:.2f}%{flag}',
                ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels)
    ax.set_ylabel("LOD 切换距离 d*（世界单位）")
    ax.set_title("切换距离：与画幅成正比、随视场角增大而减小（柱顶为该点非线性残差）")
    ax.legend(fontsize=9)
    ax.grid(True, axis="y", alpha=0.25)
    fig.tight_layout()
    save(fig, "switch_distance")


def read_residual_curve():
    with open(os.path.join(DATA, "residual_curve.csv"), newline="") as f:
        return [(float(r["distance"]), float(r["residual"]))
                for r in csv.DictReader(f)]


def plot_residual(sw):
    """固定代表位姿的平滑残差物理曲线，叠加各配置包络工作点。

    残差比与焦距/FOV 无关，只由离轴几何决定，是一条随距离单调衰减的曲线。
    各 FOV 切换距离不同：90° 工作点最近、落在残差更高处，可能越过 0.1% 阈值。
    工作点取全时刻包络残差（switch.csv），曲线取固定位姿（residual_curve.csv）。
    """
    curve = read_residual_curve()
    curve = [(d, r) for d, r in curve if d >= 1.5]
    fig, ax = plt.subplots(figsize=(8.5, 5.2))
    ax.semilogx([d for d, _ in curve], [r for _, r in curve],
                color="#374151", lw=2, label="固定位姿非线性残差（与 FOV 无关）")
    ax.axhline(0.001, color="#dc2626", lw=1.2, ls="--", label="切早判定阈值 0.1%")
    for r in sw:
        if r["h"] != 1080:
            continue
        c = FOV_COLOR[r["fov"]]
        ax.scatter([r["d_para"]], [r["residual"]], s=100, color=c, zorder=5,
                   edgecolor="#111827",
                   label=f"F={r['fov']}° 包络工作点 d*={r['d_para']:.1f}"
                         + ("（切早）" if r["early"] == "YES" else ""))
    ax.set_xlabel("距离 d（世界单位，对数轴）")
    ax.set_ylabel("相对非线性残差  实测/近轴 − 1")
    ax.set_title("残差随距离衰减；宽视场切换点最近，落在残差超阈值区，判定切早")
    ax.grid(True, which="both", alpha=0.25)
    ax.legend(fontsize=8.5, loc="upper right")
    fig.tight_layout()
    save(fig, "nonlinear_residual")


def main():
    rows = read_sweep()
    sw = read_switch()
    plot_error_curves(rows)
    plot_switch_bars(sw)
    plot_residual(sw)
    print("wrote:", *sorted(p for p in os.listdir(DATA) if p.endswith((".svg", ".png"))))


if __name__ == "__main__":
    main()
