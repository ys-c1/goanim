# -*- coding: utf-8 -*-
"""
三硬约束下的下肢关节空间可行域分析。

模型（单支撑腿，骨盆为根，右腿；+x 向外, +y 向前, +z 向上）
  关节向量 q = (alpha, beta, gamma, delta, eps, h)
    alpha  髋关节外展角 (deg)，正=向外
    beta   髋关节屈角 (deg)，正=向前屈
    gamma  膝关节屈角 (deg)，正=屈膝
    delta  膝关节额状面角 (deg)，正=外翻(valgus, 膝向内)，负=内翻(varus, 膝向外)
    eps    踝关节跖/背屈角 (deg)
    h      骨盆高度 / 站立高度 H0（无量纲比例）
  几何：股骨 L_f=4 格，胫骨 L_t=4 格，站立骨盆高 H0=8 格，足长 L_foot=1.5 格。

三条硬约束：
  C1 骨盆高度:  h >= 0.8                         （g1 = h - 0.8）
  C2 膝不内翻:  delta >= 0                       （g2 = delta，单位 deg）
  C3 脚不离地超过 2 格: 0 <= z_heel, z_toe <= 2  （g3a = 2 - max(z_toe,z_heel)
                                                  g3b = min(z_heel,z_toe)）
"""
import json
import math
import os

import numpy as np

# ---------- 骨架常量（格） ----------
L_F = 4.0          # 股骨
L_T = 4.0          # 胫骨
L_FOOT = 1.5       # 足长（踝点在足心中点）
H0 = 8.0           # 站立骨盆高度
FOOT_LIMIT = 2.0   # 离地上限（格）
PELVIS_MIN = 0.8   # 骨盆高度比例下限

DEG = math.pi / 180.0


def rx(a):
    """批量绕 x 轴旋转矩阵，a 形状 (N,)，返回 (N,3,3)。"""
    c, s = np.cos(a), np.sin(a)
    z = np.zeros_like(a)
    o = np.ones_like(a)
    return np.stack([
        np.stack([o, z, z], -1),
        np.stack([z, c, -s], -1),
        np.stack([z, s, c], -1),
    ], -2)


def ry(a):
    c, s = np.cos(a), np.sin(a)
    z = np.zeros_like(a)
    o = np.ones_like(a)
    return np.stack([
        np.stack([c, z, s], -1),
        np.stack([z, o, z], -1),
        np.stack([-s, z, c], -1),
    ], -2)


def forward_kinematics(alpha, beta, gamma, delta, eps, h_ratio):
    """返回踝点、脚跟、脚尖坐标（格），形状各为 (N,3)。"""
    a, b, g, d, e = [np.asarray(x, float) * DEG
                     for x in (alpha, beta, gamma, delta, eps)]
    h_ratio = np.asarray(h_ratio, float)
    # R_f: 髋部（外展 alpha 再屈 beta）；膝部叠加额状面 delta 与屈曲 gamma；踝 eps
    r_f = ry(a) @ rx(b)
    r_leg = r_f @ ry(d) @ rx(g)
    r_ank = r_leg @ rx(e)

    down = np.zeros((len(a), 3, 1))
    down[:, 2, 0] = -1.0
    fwd = np.zeros((len(a), 3, 1))
    fwd[:, 1, 0] = 1.0

    d_fem = (r_f @ down)[:, :, 0]
    d_tib = (r_leg @ down)[:, :, 0]
    d_foot = (r_ank @ fwd)[:, :, 0]

    hip = np.zeros((len(a), 3))
    hip[:, 2] = h_ratio * H0
    knee = hip + L_F * d_fem
    ankle = knee + L_T * d_tib
    heel = ankle - 0.5 * L_FOOT * d_foot
    toe = ankle + 0.5 * L_FOOT * d_foot
    return hip, knee, ankle, heel, toe


def grid_nodes(intervals, step_deg, step_h):
    """从区间下界起按步长取网格节点；最后不足一步则补上端点。"""
    axes = []
    for name, lo, hi in intervals:
        step = step_h if name == "h" else step_deg
        n = int(math.floor((hi - lo) / step + 1e-12))
        vals = np.round(lo + np.arange(n + 1) * step, 9)
        vals = vals[vals <= hi + 1e-9]
        if len(vals) == 0 or vals[-1] < hi - 1e-9:
            vals = np.append(vals, hi)
        axes.append(vals)
    mesh = np.meshgrid(*axes, indexing="ij")
    return [m.reshape(-1) for m in mesh], [len(v) for v in axes]


# 三组动作区间：(名称, 下界, 上界)，角度为度，h 为比例
GROUPS = {
    "A_浅蹲": [
        ("alpha", -15, 15), ("beta", 0, 30), ("gamma", 0, 45),
        ("delta", -5, 10), ("eps", -15, 15), ("h", 0.85, 1.00),
    ],
    "B_内扣深蹲": [
        ("alpha", 10, 30), ("beta", 20, 50), ("gamma", 30, 70),
        ("delta", -10, -2), ("eps", -20, 15), ("h", 0.80, 0.95),
    ],
    "C_低位团身": [
        ("alpha", -10, 10), ("beta", 45, 70), ("gamma", 75, 105),
        ("delta", -5, 10), ("eps", -10, 30), ("h", 0.60, 0.78),
    ],
}


def evaluate(intervals, step_deg, step_h):
    (al, be, ga, de, ep, hh), axis_n = grid_nodes(
        intervals, step_deg, step_h)
    hip, knee, ankle, heel, toe = forward_kinematics(al, be, ga, de, ep, hh)

    z_heel, z_toe = heel[:, 2], toe[:, 2]
    g1 = hh - PELVIS_MIN                       # >= 0
    g2 = de                                    # >= 0 (deg)
    g3_up = FOOT_LIMIT - np.maximum(z_heel, z_toe)   # 脚最高点 <= 2
    g3_dn = np.minimum(z_heel, z_toe)                # 脚不穿地 >= 0

    m1, m2, m3u, m3d = g1 >= 0, g2 >= 0, g3_up >= 0, g3_dn >= 0
    feasible = m1 & m2 & m3u & m3d

    total = len(hh)
    out = {
        "total_nodes": total,
        "axis_nodes": dict(zip([i[0] for i in intervals], axis_n)),
        "pass_C1_pelvis": int(m1.sum()),
        "pass_C2_knee": int(m2.sum()),
        "pass_C3_foot": int((m3u & m3d).sum()),
        "feasible_nodes": int(feasible.sum()),
        # 最大裕度 < 0 即该约束单独即可判死整个区间
        "max_margin_g1": float(g1.max()),
        "max_margin_g2_deg": float(g2.max()),
        "max_margin_g3_up": float(g3_up.max()),
        "max_margin_g3_down": float(g3_dn.max()),
        "min_foot_height": float(min(z_heel.min(), z_toe.min())),
        "max_foot_height": float(max(z_heel.max(), z_toe.max())),
    }
    # 单元体积（角度轴转弧度），体积 = 可行格数 * 单格体积
    cell_vol = (math.radians(step_deg) ** 5) * step_h
    out["cell_volume_rad5_grid"] = cell_vol
    out["feasible_volume_rad5_grid"] = out["feasible_nodes"] * cell_vol
    return out, feasible, (al, be, ga, de, ep, hh), (z_heel, z_toe)


def witness_check():
    """从 A 组实际可行节点中取裕度最均衡的内点作为非空见证。"""
    out, feasible, (al, be, ga, de, ep, hh), (z_heel, z_toe) = evaluate(
        GROUPS["A_浅蹲"], 15.0, 0.40)
    assert feasible.any(), "A 组粗网格即无可行点"
    idx = np.flatnonzero(feasible)
    g1 = hh[idx] - PELVIS_MIN
    g2 = de[idx]
    g3u = FOOT_LIMIT - np.maximum(z_heel[idx], z_toe[idx])
    g3d = np.minimum(z_heel[idx], z_toe[idx])
    # 归一化最小裕度最大者
    score = np.minimum.reduce([g1 / 0.2, g2 / 15.0, g3u / 2.0, g3d / 2.0])
    k = idx[int(np.argmax(score))]
    return {
        "q": {"alpha": float(al[k]), "beta": float(be[k]),
              "gamma": float(ga[k]), "delta": float(de[k]),
              "eps": float(ep[k]), "h": float(hh[k])},
        "heel_z": float(z_heel[k]), "toe_z": float(z_toe[k]),
        "margin_g1": float(g1[list(idx).index(k)]),
        "margin_g2_deg": float(g2[list(idx).index(k)]),
        "margin_g3_up": float(g3u[list(idx).index(k)]),
        "margin_g3_down": float(g3d[list(idx).index(k)]),
    }


def main():
    results = {"coarse_15deg": {}, "fine_10deg": {}, "refine_7p5deg": {}}
    for label, sd, sh in (("coarse_15deg", 15.0, 0.40),
                          ("fine_10deg", 10.0, 0.30),
                          ("refine_7p5deg", 7.5, 0.25)):
        for name, iv in GROUPS.items():
            out, *_ = evaluate(iv, sd, sh)
            results[label][name] = out

    results["witness_A"] = witness_check()

    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "results.json"), "w", encoding="utf-8") as f:
        json.dump(results, f, ensure_ascii=False, indent=2)

    # 控制台摘要
    for label in ("coarse_15deg", "fine_10deg", "refine_7p5deg"):
        print(f"==== 网格 {label} ====")
        for name, r in results[label].items():
            print(f"\n[{name}] 总节点 {r['total_nodes']}  轴分段 {r['axis_nodes']}")
            print(f"  过 C1(骨盆) {r['pass_C1_pelvis']}  过 C2(膝) {r['pass_C2_knee']}  "
                  f"过 C3(脚) {r['pass_C3_foot']}  全过 {r['feasible_nodes']}")
            print(f"  立方格体积(rad^5·格) = {r['feasible_volume_rad5_grid']:.5f}")
            print(f"  最大裕度: g1={r['max_margin_g1']:+.3f}  "
                  f"g2={r['max_margin_g2_deg']:+.2f}°  "
                  f"g3上={r['max_margin_g3_up']:+.3f}格  g3下={r['max_margin_g3_down']:+.3f}格")
            print(f"  脚高范围 [{r['min_foot_height']:.3f}, {r['max_foot_height']:.3f}] 格")
    w = results["witness_A"]
    print("\n==== A 组内点见证（取自粗网格可行节点）====")
    print(json.dumps(w, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
