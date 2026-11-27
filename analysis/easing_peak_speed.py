#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""缓动曲线导数峰值 ↔ 角速度上限：不等式约束、贝塞尔控制点可行域与临界位置。

口径（与 artifacts/easing_peak_speed.md 一致）：
  * 关键帧之间只有一段，总时长 T 固定；归一化时间 u = t/T ∈ [0,1]。
  * 缓动 f:[0,1]->[0,1]，f(0)=0, f(1)=1，单调不减、C1。
  * 该骨在两关键帧间的旋转角 Δθ（度），绕固定轴走短弧，
    则 θ(u)=θ0+Δθ f(u)，角速度 ω(u)=Δθ/T · f'(u) ≥ 0。
    峰值角速度 ω_peak = Δθ/T · M，M = max f'。
  * 上限 ω_max（度/秒）：ω_peak ≤ ω_max  ⇔  M ≤ K := ω_max·T/Δθ。
  * 贝塞尔缓动：P0=(0,0), P1=(x1,y1), P2=(x2,y2), P3=(1,1)，坐标均已归一化到 [0,1]。
    f(u)=y(s)，x(s)=u，链式法则 f'(u)=y'(s)/x'(s)。

本脚本只用标准库，既做解析求解，也用稠密采样交叉核对；主结论是闭式，
数值仅作独立验证。输出 artifacts/easing_peak_speed.json。
"""
import json
import math
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ART = os.path.join(ROOT, "artifacts")


# ----------------------------------------------------------------- 贝塞尔基元
def bez_xy(x1, y1, x2, y2, s):
    m = 1.0 - s
    b0 = m * m * m
    b1 = 3.0 * m * m * s
    b2 = 3.0 * m * s * s
    b3 = s * s * s
    return b1 * x1 + b2 * x2 + b3, b1 * y1 + b2 * y2 + b3


def bez_dxdy(x1, y1, x2, y2, s):
    """dx/ds 与 dy/ds。"""
    m = 1.0 - s
    dx = 3.0 * (m * m * x1 + 2.0 * m * s * (x2 - x1) + s * s * (1.0 - x2))
    dy = 3.0 * (m * m * y1 + 2.0 * m * s * (y2 - y1) + s * s * (1.0 - y2))
    return dx, dy


def fprime(x1, y1, x2, y2, s):
    dx, dy = bez_dxdy(x1, y1, x2, y2, s)
    if dx <= 1e-15:
        return math.inf
    return dy / dx


# --------------------------------------------------- 一般贝塞尔缓动的精确峰值
def peak_derivative_exact(x1, y1, x2, y2):
    """max_{s∈[0,1]} y'/x' 的精确值（候选：两端极限 + 驻点二次方程的根）。

    令 N/3 = n0 + n1 s + n2 s^2，D/3 = d0 + d1 s + d2 s^2，
    n0=y1, n1=2y2-4y1, n2=3y1-3y2+1（D 同理，把 y 换成 x）。
    驻点满足 N'D - N D' = 0，即二次方程 A s^2 + B s + C = 0：
      A = n2*d1 - n1*d2, B = 2*(n2*d0 - n0*d2), C = n1*d0 - n0*d1。
    """
    n = (y1, 2.0 * y2 - 4.0 * y1, 3.0 * y1 - 3.0 * y2 + 1.0)
    d = (x1, 2.0 * x2 - 4.0 * x1, 3.0 * x1 - 3.0 * x2 + 1.0)
    n0, n1, n2 = n
    d0, d1, d2 = d
    A = n2 * d1 - n1 * d2
    B = 2.0 * (n2 * d0 - n0 * d2)
    C = n1 * d0 - n0 * d1

    def ratio_at(s):
        # 端点用幂基系数的极限：N(0)=n0, D(0)=d0；N(1)=Σn, D(1)=Σd。
        if s <= 0.0:
            if d0 > 1e-15:
                return n0 / d0
            if n0 > 1e-15:
                return math.inf          # y'不消失而 x'消失 -> 角速度无界
            if d1 > 1e-15:               # 二者同时消失，取下一阶
                return n1 / d1
            if n1 > 1e-15:
                return math.inf
            return n2 / d2
        if s >= 1.0:
            dS = d0 + d1 + d2
            nS = n0 + n1 + n2
            if dS > 1e-15:
                return nS / dS
            if nS > 1e-15:
                return math.inf
            if d1 + 2.0 * d2 > 1e-15:
                return (n1 + 2.0 * n2) / (d1 + 2.0 * d2)
            if n1 + 2.0 * n2 > 1e-15:
                return math.inf
            return n2 / d2
        return fprime(x1, y1, x2, y2, s)

    cands = [0.0, 1.0]
    roots = []
    if abs(A) > 1e-15:
        disc = B * B - 4.0 * A * C
        if disc >= 0.0:
            sq = math.sqrt(disc)
            roots = [(-B + sq) / (2.0 * A), (-B - sq) / (2.0 * A)]
    elif abs(B) > 1e-15:
        roots = [-C / B]
    for r in roots:
        if 1e-12 < r < 1.0 - 1e-12:
            cands.append(r)
    best_s, best = None, -1.0
    for s in cands:
        v = ratio_at(s)
        if v > best:
            best, best_s = v, s
    return best, best_s, roots


def peak_derivative_dense(x1, y1, x2, y2, n=200001):
    best_s, best = None, -1.0
    for i in range(n):
        s = i / (n - 1)
        v = fprime(x1, y1, x2, y2, s)
        if v > best:
            best, best_s = v, s
    return best, best_s


# ------------------------------------------------ 对称单参数族：闭式解与验证
def M_symmetric(a):
    """P1=(a,0), P2=(1-a,1) 的峰值导数闭式：1/(1-a)，0<=a<1/2。"""
    return 1.0 / (1.0 - a)


def verify_symmetric():
    """数值核对闭式 1/(1-a)：峰值位置应在 s=1/2。

    a=0 时 y'/x' 在 s=0 与 s=1 退化为 0/0，端点比值靠二阶项才定义（=1），
    这里对 a=0 单独取稠密内部采样并跳过端点，避免把 0/0 当成无穷。
    """
    worst = 0.0
    rows = []
    for k in range(0, 51):
        a = 0.5 * k / 100.0  # a ∈ [0,0.5)
        if k == 0:
            continue
        ex, s_ex, _ = peak_derivative_exact(a, 0.0, 1.0 - a, 1.0)
        dn, _ = peak_derivative_dense(a, 0.0, 1.0 - a, 1.0, 40001)
        worst = max(worst, abs(ex - M_symmetric(a)), abs(dn - M_symmetric(a)))
        rows.append({
            "a": round(a, 6),
            "M_exact": ex,
            "M_dense": dn,
            "M_closed": M_symmetric(a),
            "argmax_s": s_ex,
        })
    # a=0（直线）单独用内部采样核对
    dn0, _ = peak_derivative_dense(0.0, 0.0, 1.0, 1.0, 40001)
    rows.append({"a": 0.0, "M_exact": 1.0, "M_dense": dn0,
                 "M_closed": 1.0, "argmax_s": None})
    return worst, rows


def verify_general():
    """随机合法缓动上，精确求解 vs 稠密采样。"""
    import random
    rng = random.Random(20261128)
    worst = 0.0
    cases = 0
    for _ in range(4000):
        x1 = rng.random()
        x2 = rng.uniform(x1, 1.0)
        y1 = rng.random()
        y2 = rng.uniform(y1, 1.0)
        if x1 == x2 == 0.0 or x1 == x2 == 1.0:
            continue
        ex, s_ex, _ = peak_derivative_exact(x1, y1, x2, y2)
        dn, _ = peak_derivative_dense(x1, y1, x2, y2, 20001)
        if math.isfinite(ex) and math.isfinite(dn):
            worst = max(worst, abs(ex - dn))
            cases += 1
    return worst, cases


# ---------------------------------------------------- 控制点折线斜率的充分条件
def box_condition_ok(x1, y1, x2, y2, K):
    """导数控制值逐个 <= K 倍：y1<=Kx1, y2-y1<=K(x2-x1), 1-y2<=K(1-x2)。

    由于 y'(s)=ΣB_i(s)Y_i、x'(s)=ΣB_i(s)X_i，Bernstein 权非负，
    逐项 Y_i <= K X_i 即足以保证 y'(s) <= K x'(s) 对所有 s 成立。
    """
    return (y1 <= K * x1 + 1e-12
            and (y2 - y1) <= K * (x2 - x1) + 1e-12
            and (1.0 - y2) <= K * (1.0 - x2) + 1e-12)


# ------------------------------------------------------------------- 场景与三组
def scenario():
    theta_deg = 90.0   # 两关键帧之间的旋转角
    T = 1.0            # 总时长，固定
    w_max = 120.0      # 允许的峰值角速度上限（度/秒）
    K = w_max * T / theta_deg
    a_crit = 1.0 - 1.0 / K
    return theta_deg, T, w_max, K, a_crit


def groups():
    """同族三档：保守 / 恰好临界 / 激进。P1=(a,0), P2=(1-a,1)。"""
    return [
        {"id": "G1", "role": "保守", "a": 0.10},
        {"id": "G2", "role": "临界", "a": 0.25},
        {"id": "G3", "role": "激进", "a": 0.40},
    ]


def solve_a_crit_bisect(K, lo=0.0, hi=0.5):
    """在对称族上用二分求 M(a)=K 的根（独立于闭式，验证 1-1/K）。"""
    for _ in range(100):
        mid = 0.5 * (lo + hi)
        val, _, _ = peak_derivative_exact(mid, 0.0, 1.0 - mid, 1.0)
        if val < K:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def main():
    theta_deg, T, w_max, K, a_crit = scenario()
    a_crit_num = solve_a_crit_bisect(K)
    print(f"临界位置: 闭式 a*={a_crit:.10f}; 二分(精确峰值) a*={a_crit_num:.10f}; 差={abs(a_crit-a_crit_num):.2e}")

    worst_sym, rows = verify_symmetric()
    worst_gen, n_gen = verify_general()

    out = {
        "scenario": {
            "delta_theta_deg": theta_deg,
            "T_sec": T,
            "omega_cap_deg_per_sec": w_max,
            "K_dimensionless": K,
            "a_crit": a_crit,
            "critical_P1": [a_crit, 0.0],
            "critical_P2": [1.0 - a_crit, 1.0],
            "average_omega_deg_per_sec": theta_deg / T,
            "a_crit_bisect_check": a_crit_num,
        },
        "verification": {
            "symmetric_max_abs_error": worst_sym,
            "general_max_abs_error": worst_gen,
            "general_cases": n_gen,
            "symmetric_samples": rows,
        },
        "groups": [],
    }

    print(f"K = omega_max*T/dtheta = {K:.6f}")
    print(f"a_crit = 1 - 1/K = {a_crit:.6f}  ->  P1*=({a_crit:.4f},0) P2*=({1-a_crit:.4f},1)")
    print(f"闭式 vs 数值最大偏差: 对称族 {worst_sym:.3e}, 一般族 {worst_gen:.3e} ({n_gen} 例)")
    print()
    print(f"{'组':<3} {'角色':<4} {'P1':<13} {'P2':<13} {'M':>9} {'w_peak':>10} {'上限':>7} {'偏差':>8} 判定")
    for g in groups():
        a = g["a"]
        M = M_symmetric(a)
        w_peak = theta_deg / T * M
        dev = w_peak - w_max
        verdict = "超限" if dev > 1e-9 else ("临界" if abs(dev) <= 1e-9 else "合格")
        rec = {
            "id": g["id"],
            "role": g["role"],
            "P1": [a, 0.0],
            "P2": [1.0 - a, 1.0],
            "M": M,
            "omega_peak_deg_per_sec": w_peak,
            "omega_cap_deg_per_sec": w_max,
            "deviation_deg_per_sec": dev,
            "verdict": verdict,
            "over_limit": dev > 1e-9,
            "numerical_peak_dense": peak_derivative_dense(a, 0.0, 1.0 - a, 1.0, 200001)[0] * theta_deg / T,
        }
        out["groups"].append(rec)
        mark = "  <-- 超限，控制点见左" if rec["over_limit"] else ""
        print(f"{g['id']:<3} {g['role']:<4} ({a:.2f},0.00)   ({1-a:.2f},1.00)   "
              f"{M:9.6f} {w_peak:10.4f} {w_max:7.1f} {dev:+8.3f} {verdict}{mark}")

    # 仓库现有 ease() 即 cubic-bezier(1/3,0,2/3,1)，a=1/3
    a_repo = 1.0 / 3.0
    M_repo = M_symmetric(a_repo)
    out["repo_ease"] = {
        "control_points": [[a_repo, 0.0], [1.0 - a_repo, 1.0]],
        "M": M_repo,
        "omega_peak_deg_per_sec": theta_deg / T * M_repo,
        "deviation_deg_per_sec": theta_deg / T * M_repo - w_max,
        "note": "internal/clip.ease(u)=-2u^3+3u^2 等价于 cubic-bezier(1/3,0,2/3,1)",
    }
    print()
    print(f"仓库现有 ease(): P1=({a_repo:.4f},0) P2=({1-a_repo:.4f},1) "
          f"M={M_repo:.6f} w_peak={theta_deg/T*M_repo:.4f} 偏差={theta_deg/T*M_repo-w_max:+.3f} 超限")

    # 充分条件（Bernstein 逐项）在随机合法缓动上的紧性统计
    import random as _random
    rng = _random.Random(20261128)
    box_ok = 0
    box_max = 0.0
    trials = 200000
    for _ in range(trials):
        x1 = rng.random()
        x2 = rng.uniform(x1, 1.0)
        y1 = rng.random()
        y2 = rng.uniform(y1, 1.0)
        if not box_condition_ok(x1, y1, x2, y2, K):
            continue
        box_ok += 1
        ex, _, _ = peak_derivative_exact(x1, y1, x2, y2)
        box_max = max(box_max, ex)
    out["box_condition"] = {
        "trials": trials,
        "admissible": box_ok,
        "max_peak_among_admissible": box_max,
        "K": K,
        "tight_ratio": box_max / K,
    }
    print(f"\nBernstein 逐项充分条件: {box_ok}/{trials} 组可行, 其中最大峰值 {box_max:.6f} <= K={K:.6f}, "
          f"紧度比 {box_max/K:.6f}")

    # 临界点随上限变化的表（同一 T、Δθ）
    table = []
    for wc in [90.0, 100.0, 120.0, 135.0, 150.0, 180.0, 240.0]:
        kk = wc * T / theta_deg
        table.append({
            "omega_cap_deg_per_sec": wc,
            "K": kk,
            "a_crit": 1.0 - 1.0 / kk,
            "critical_P1": [1.0 - 1.0 / kk, 0.0],
            "critical_P2": [1.0 / kk, 1.0],
        })
    out["cap_table"] = table
    print("\n不同上限下的临界 a*（T、Δθ 固定）:")
    print(f"  {'w_max':>7} {'K':>9} {'a*':>9}  P1*        P2*")
    for r in table:
        print(f"  {r['omega_cap_deg_per_sec']:7.1f} {r['K']:9.6f} {r['a_crit']:9.6f}  "
              f"({r['critical_P1'][0]:.4f},0)  ({r['critical_P2'][0]:.4f},1)")

    os.makedirs(ART, exist_ok=True)
    path = os.path.join(ART, "easing_peak_speed.json")
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=2)
    print("\nwrote", path)


if __name__ == "__main__":
    main()
