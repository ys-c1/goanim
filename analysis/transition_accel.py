# -*- coding: utf-8 -*-
"""状态机过渡：角加速度峰值的解析解与数值核验。

模型：过渡区间 t in [0, T]，归一化 u = t/T。
角速度从 w0 平滑过渡到 w1，令 Δω = |w1 - w0|。
  三次: ω(u) = w0 + Δω·S3(u),  S3(u) = 3u² - 2u³
  五次: ω(u) = w0 + Δω·S5(u),  S5(u) = 10u³ - 15u⁴ + 6u⁵
角加速度 α(u) = dω/dt = (Δω/T)·S''(u)。
单位：角速度 deg/s，角加速度 deg/s²。
仅用标准库，运行方式: python3 -I transition_accel.py
"""

import math

# ---- 场景参数（评审问题未给具体数，取一组代表性数值）----
D_OMEGA = 120.0          # 两端角速度差 |w1-w0|，deg/s
DURATIONS = [0.2, 0.3, 0.5]
CAPS = [1200.0, 2000.0]  # 两档角加速度上限，deg/s^2

# 解析峰值系数：
#   max|S3''| = 6，出现在端点 u=0,1
#   max|S5''| = 10√3/3 ≈ 5.7735，出现在 u=(3±√3)/6 ≈ 0.2113, 0.7887
K3 = 6.0
K5 = 10.0 * math.sqrt(3.0) / 3.0
U_PEAK5 = (3.0 - math.sqrt(3.0)) / 6.0


def s3_pp(u):
    return 6.0 - 12.0 * u


def s5_pp(u):
    return 60.0 * u - 180.0 * u * u + 120.0 * u * u * u


def numeric_peak(s_pp, n=2_000_001):
    """密采样求 max|S''| 及取到峰值的 u，与解析系数对照。"""
    m, um = 0.0, 0.0
    for i in range(n):
        u = i / (n - 1)
        v = abs(s_pp(u))
        if v > m:
            m, um = v, u
    return m, um


def main():
    print("== 峰值系数核验（解析 vs 200 万点数值采样） ==")
    p3, u3 = numeric_peak(s3_pp)
    p5, u5 = numeric_peak(s5_pp)
    print(f"三次 max|S3''|: 解析 {K3:.6f}  数值 {p3:.6f} @u={u3:.4f}（端点）")
    print(f"五次 max|S5''|: 解析 {K5:.6f}  数值 {p5:.6f} @u={u5:.4f}"
          f"（解析位置 {U_PEAK5:.4f} / {1-U_PEAK5:.4f}）")
    print(f"附注: 五次曲线中点 S5''(0.5) = {s5_pp(0.5):.6f}（角加速度在中点过零换号）")
    print()

    for name, k in (("三次 S3", K3), ("五次 S5", K5)):
        print(f"== {name}：峰值角加速度 = {k:.4f}·Δω/T = {k * D_OMEGA:.2f}/T ==")
        t_min_by_cap = [k * D_OMEGA / cap for cap in CAPS]
        for cap, tmin in zip(CAPS, t_min_by_cap):
            print(f"  上限 {cap:6.0f} deg/s² -> 最短过渡 T* = {tmin:.4f} s")
        print(f"  {'T(s)':>5} {'峰值α(deg/s²)':>14} {'对1200差值':>12} "
              f"{'对2000差值':>12}  判定（短于T*的组标出）")
        for T in DURATIONS:
            peak = k * D_OMEGA / T
            d1 = peak - CAPS[0]
            d2 = peak - CAPS[1]
            flags = []
            for cap, tmin in zip(CAPS, t_min_by_cap):
                if T < tmin:
                    flags.append(f"短于T*({cap:.0f}档)")
            verdict = "，".join(flags) if flags else "两档均满足"
            print(f"  {T:5.2f} {peak:14.2f} {d1:+12.2f} {d2:+12.2f}  {verdict}")
        # 可达性：T=T* 时峰值应恰好等于上限
        T_star = t_min_by_cap[0]
        peak_at_star = k * D_OMEGA / T_star
        print(f"  可达性核验: T=T*={T_star:.4f}s 时峰值 α = {peak_at_star:.6f}"
              f"（应恰好等于 {CAPS[0]:.0f}）")
        print()


if __name__ == "__main__":
    main()
