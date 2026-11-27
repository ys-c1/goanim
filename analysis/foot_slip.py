#!/usr/bin/env python3
"""滑步量分析：合成三组步态，按足端离地高度 < 1 格判定支撑期，
计算无滑步前进速度（支撑期足端平均水平速度）与方差型下界。

输出：
  artifacts/gaits/gaits.csv    合成轨迹（时刻、离地高度、足端世界水平速度、支撑标记）
  artifacts/gaits/results.json 各组统计量
"""
import csv
import json
import math
import os
import statistics

# ---- 采样设定 -----------------------------------------------------------
DT = 1.0 / 60.0            # 60 Hz
PERIOD = 1.2               # 一个步态周期 1.2 s
N = round(PERIOD / DT)     # 每周期样本数 = 72
STANCE_FRAC = 0.6          # 支撑相占空比
STANCE_N = round(N * STANCE_FRAC)  # 支撑样本数
HEIGHT_THRESHOLD = 1.0     # 离地高度低于一格（1 格）判定为支撑
OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                       "artifacts", "gaits")


def stance_speed(group, s):
    """支撑期内足端世界水平速度，s 为支撑相内归一化时间 [0,1)。"""
    if group == "A_uniform":
        return 1.0
    if group == "B_linear":
        return 1.0 + 2.0 * s            # 1 -> 3，线性
    if group == "C_sine":
        return 2.5 + 1.2 * math.sin(2.0 * math.pi * s)  # 均值 2.5
    raise KeyError(group)


def build_group(group):
    """生成一周期轨迹，返回样本列表。"""
    rows = []
    # 先算支撑速度与支撑位移，摆动期给一个等速回摆使循环轨迹闭合
    sup_v = [stance_speed(group, k / STANCE_N) for k in range(STANCE_N)]
    sup_disp = DT * sum(sup_v)
    swing_n = N - STANCE_N
    swing_v = -sup_disp / (swing_n * DT)
    for k in range(N):
        t = k * DT
        in_stance = k < STANCE_N
        if in_stance:
            h = 0.0
            vx = sup_v[k]
        else:
            h = 1.5                     # 摆动相抬到 1.5 格，高于阈值
            vx = swing_v
        rows.append({"t": t, "h": h, "vx": vx, "stance": int(in_stance)})
    return rows


def analyze(group, rows):
    stance = [r for r in rows if r["h"] < HEIGHT_THRESHOLD]
    v = [r["vx"] for r in stance]
    n = len(v)
    T = n * DT
    mean = sum(v) / n
    var = sum((x - mean) ** 2 for x in v) / n          # 总体方差 sigma^2
    std = math.sqrt(var)
    mad = sum(abs(x - mean) for x in v) / n            # 均值处平均绝对偏差
    med = statistics.median(v)
    mad_med = sum(abs(x - med) for x in v) / n         # 中位数处 MAD（L1 全局最小）
    vmin, vmax = min(v), max(v)
    rng = vmax - vmin
    # 长度滑步 L(V) = dt * sum |v_k - V|
    L_at_mean = DT * sum(abs(x - mean) for x in v)     # = T * MAD
    L_min = DT * sum(abs(x - med) for x in v)          # 中位数最小化 L1
    # L2 能量 Q(V) = dt * sum (v_k - V)^2；最小值 T*sigma^2
    Q_min = DT * sum((x - mean) ** 2 for x in v)       # = T * sigma^2
    # 方差型长度下界：MAD >= sigma^2 / (b-a) （Bhatia-Davis 型，见报告）
    range_bound = T * (var / rng) if rng > 0 else 0.0
    return {
        "group": group,
        "stance_samples": n,
        "stance_duration_s": T,
        "v_mean_no_slip": mean,
        "v_median": med,
        "variance": var,
        "stddev": std,
        "T_sigma2_energy_m2_per_s": T * var,
        "T_sigma_length_m": T * std,
        "MAD_at_mean_m_per_s": mad,
        "L_at_vmean_m": L_at_mean,
        "L_min_m": L_min,
        "variance_range_lower_bound_m": range_bound,
        "v_min": vmin,
        "v_max": vmax,
        "stance_displacement_m": DT * sum(v),
    }


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    groups = ["A_uniform", "B_linear", "C_sine"]
    results = []
    csv_path = os.path.join(OUT_DIR, "gaits.csv")
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["group", "t_s", "foot_height_cells", "foot_world_vx_mps", "in_stance"])
        for g in groups:
            rows = build_group(g)
            for r in rows:
                w.writerow([g, f"{r['t']:.6f}", f"{r['h']:.3f}",
                            f"{r['vx']:.6f}", r["stance"]])
            results.append(analyze(g, rows))
    with open(os.path.join(OUT_DIR, "results.json"), "w") as f:
        json.dump({"dt": DT, "period": PERIOD, "height_threshold_cells": HEIGHT_THRESHOLD,
                   "results": results}, f, indent=2, ensure_ascii=False)

    hdr = ("组          N    T(s)   V*=均值   中位数    方差σ²     "
           "Tσ²        L(V*)=T·MAD  L最小      方差range界")
    print(hdr)
    for r in results:
        print(f"{r['group']:<11} {r['stance_samples']:<4d} {r['stance_duration_s']:.4f} "
              f"{r['v_mean_no_slip']:8.5f} {r['v_median']:8.5f} {r['variance']:9.6f} "
              f"{r['T_sigma2_energy_m2_per_s']:9.6f} {r['L_at_vmean_m']:10.6f} "
              f"{r['L_min_m']:9.6f} {r['variance_range_lower_bound_m']:9.6f}")
    print("\n连续解析对照：B 组 σ²→1/3=%.6f；C 组 σ²→0.72；A 组 σ²=0" % (1.0 / 3.0))


if __name__ == "__main__":
    main()
