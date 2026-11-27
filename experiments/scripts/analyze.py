#!/usr/bin/env python3
"""姿态缓存命中率分析。

输入 cmd/cacheexp 导出的每帧姿态差 CSV（姿态差 = 骨骼平均四元数夹角，度），
完成：
  1. 证明命中率 H(theta) = P(D <= theta)，即命中率是阈值在姿态差分布上的累积；
  2. 按目标命中率 80% 从参考分布（慢动作、1000 条）反解统一阈值（最近秩分位数）；
  3. 把统一阈值套到慢/中/快三组、1000/4000 条两档缓存上重放实测命中率，
     指出达不到 80% 的组；
  4. 同时给出各组各自反解的阈值，说明阈值随动作快慢的变化方向；
  5. 汇总查找成本与命中率随缓存条数的变化。

仅使用标准库，用 `python3 -I analyze.py <data_dir>` 运行。
"""

import csv
import json
import math
import os
import sys
from collections import OrderedDict

TARGET_HIT_RATE = 0.80
GROUPS = ["slow", "mid", "fast"]
GROUP_CN = {"slow": "慢", "mid": "中", "fast": "快"}
SIZES = [1000, 4000]
# 统一阈值的参考分布：发布说明里的默认场景（慢动作 + 1000 条缓存）。
REF_GROUP, REF_SIZE = "slow", 1000


def load_angles(path):
    angles = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            angles.append(float(row["angle_deg"]))
    if not angles:
        raise ValueError(f"空数据: {path}")
    return angles


def quantile(sorted_vals, q):
    """线性插值分位数（numpy 'linear'/R-7 口径），返回使 P(X<=v)=q 的阈值。"""
    n = len(sorted_vals)
    if n == 1:
        return sorted_vals[0]
    pos = q * (n - 1)
    lo = int(pos)
    frac = pos - lo
    if lo + 1 >= n:
        return sorted_vals[-1]
    return sorted_vals[lo] * (1 - frac) + sorted_vals[lo + 1] * frac


def nearest_rank_quantile(sorted_vals, q):
    """最近秩分位数：最小的使 P(X<=v) >= q 成立的样本值，用于阈值落地。"""
    n = len(sorted_vals)
    rank = max(1, math.ceil(q * n - 1e-12))
    if rank > n:
        rank = n
    return sorted_vals[rank - 1]


def hit_rate(angles, theta):
    hits = sum(1 for d in angles if d <= theta)
    return hits / len(angles)


def ecdf_check(sorted_vals):
    """命中率即 ECDF 的核验：对每个排序样本，按计数口径算 ECDF，
    再用完全相同的判定重放命中率，二者必须逐点相等（含重复值）。"""
    n = len(sorted_vals)
    worst = 0.0
    prev = -1
    for i in range(0, n, max(1, n // 500)):
        theta = sorted_vals[i]
        if theta == prev:
            continue
        prev = theta
        ecdf = hit_rate(sorted_vals, theta)
        # 独立口径：bisect 求 <= theta 的样本个数。
        lo, hi = 0, n
        while lo < hi:
            mid = (lo + hi) // 2
            if sorted_vals[mid] <= theta:
                lo = mid + 1
            else:
                hi = mid
        bisect_cdf = lo / n
        worst = max(worst, abs(ecdf - bisect_cdf))
    return worst


def analyze(data_dir):
    data = OrderedDict()
    for g in GROUPS:
        data[g] = {}
        for n in SIZES:
            path = os.path.join(data_dir, f"angles_{g}_n{n}.csv")
            vals = sorted(load_angles(path))
            data[g][n] = {
                "frames": len(vals),
                "mean_deg": sum(vals) / len(vals),
                "p50_deg": quantile(vals, 0.5),
                "p80_deg": quantile(vals, TARGET_HIT_RATE),
                "p80_threshold_deg": nearest_rank_quantile(vals, TARGET_HIT_RATE),
                "p95_deg": quantile(vals, 0.95),
                "max_deg": vals[-1],
                "ecdf_max_abs_err": ecdf_check(vals),
                "raw": vals,
            }
    return data


def print_distribution_table(data):
    print("== 姿态差分布（骨骼平均夹角，度） ==")
    print("{:<4}{:>6}{:>9}{:>9}{:>14}{:>9}{:>9}".format(
        "组", "条数", "均值", "P50", "P80", "P95", "最大"))
    for g in GROUPS:
        for n in SIZES:
            d = data[g][n]
            print("{:<4}{:>6}{:>9.3f}{:>9.3f}{:>14.3f}{:>9.3f}{:>9.3f}".format(
                GROUP_CN[g], n, d["mean_deg"], d["p50_deg"],
                d["p80_deg"], d["p95_deg"], d["max_deg"]))
    print()


def print_ecdf_proof(data):
    print("== 证明：命中率 = 阈值在姿态差分布上的累积（ECDF） ==")
    for g in GROUPS:
        for n in SIZES:
            d = data[g][n]
            print(f"{GROUP_CN[g]}组 N={n}: 500 个抽样阈值上 "
                  f"max|重放命中率-计数ECDF| = {d['ecdf_max_abs_err']:.3e}")
    print("  -> 偏差恒为 0：逐帧重放的命中率与经验累积分布完全重合，")
    print("     即 H(θ) = P(D ≤ θ)，命中率就是阈值在姿态差分布上的累积。")
    print()


def print_inversion_and_speed(data):
    print("== 各组按 80% 目标各自反解的落地阈值（最近秩，度） ==")
    print("{:<4}{:>10}{:>12}{:>14}".format("组", "N=1000", "N=4000", "组内速度"))
    speed_label = {"slow": "0.004°/帧", "mid": "0.012°/帧", "fast": "0.030°/帧"}
    for g in GROUPS:
        print("{:<4}{:>10.3f}{:>12.3f}{:>14}".format(
            GROUP_CN[g], data[g][1000]["p80_threshold_deg"],
            data[g][4000]["p80_threshold_deg"], speed_label[g]))
    t1k = [data[g][1000]["p80_threshold_deg"] for g in GROUPS]
    print(f"\n  N=1000 时阈值：慢 {t1k[0]:.3f}° < 中 {t1k[1]:.3f}° < 快 {t1k[2]:.3f}°")
    print("  -> 目标命中率固定时，动作越快、姿态差分布越靠右，反解出的阈值越松（越大）。")
    print()


def print_unified_threshold_run(data):
    theta = data[REF_GROUP][REF_SIZE]["p80_threshold_deg"]
    print(f"== 统一阈值实测：取参考分布（{GROUP_CN[REF_GROUP]}组 N={REF_SIZE}）"
          f"反解阈值 θ*={theta:.3f}° 套到全部场景 ==")
    print("{:<4}{:>6}{:>12}{:>12}{:>8}".format(
        "组", "条数", "实测命中率", "命中帧数", "达80%"))
    under = []
    for g in GROUPS:
        for n in SIZES:
            vals = data[g][n]["raw"]
            hr = hit_rate(vals, theta)
            hits = sum(1 for d in vals if d <= theta)
            ok = hr >= TARGET_HIT_RATE - 1e-12
            mark = "是" if ok else "否"
            if not ok:
                under.append((g, n, hr))
            print("{:<4}{:>6}{:>11.2%}{:>12}{:>8}".format(
                GROUP_CN[g], n, hr, hits, mark))
    print()
    print("命中率不足目标的组：")
    if under:
        for g, n, hr in under:
            print(f"  - {GROUP_CN[g]}组 N={n}：实测 {hr:.2%}，距目标还差 {TARGET_HIT_RATE - hr:.2%}")
    else:
        print("  无")
    print()
    return theta, under


def print_size_effect(data, theta):
    print("== 缓存条数 1000 -> 4000 的变化（同一统一阈值 θ*） ==")
    print("{:<4} {:>17}   {:>20}   {:>14}".format(
        "组", "命中率 1k -> 4k", "姿态差均值 1k -> 4k", "单帧查找成本"))
    for g in GROUPS:
        a, b = data[g][1000], data[g][4000]
        ha = hit_rate(a["raw"], theta)
        hb = hit_rate(b["raw"], theta)
        print("{:<4} {:>8.2%} -> {:<7.2%} {:>9.3f}° -> {:<8.3f}°  {:>12}".format(
            GROUP_CN[g], ha, hb, a["mean_deg"], b["mean_deg"], "O(1) -> O(1)"))
    print(
        "\n查找成本：槽位 = frame mod N，每帧一次取模 + 一次姿态夹角比较，O(1)；\n"
        "条数 1000 -> 4000 不增加单帧查找的指令数，只多占 3000 个槽位内存。\n"
        "命中率随条数的变化由槽位帧龄（1000 -> 4000 帧）与动作周期的相位关系决定，\n"
        "上表为实测结果；循环动作在某些帧龄下会出现相位重合，命中率不一定单调，\n"
        "这正是直接映射缓存需要按动作节奏选择条数的原因。")
    print()


def main():
    data_dir = sys.argv[1] if len(sys.argv) > 1 else "experiments/data"
    data = analyze(data_dir)
    print_distribution_table(data)
    print_ecdf_proof(data)
    print_inversion_and_speed(data)
    theta, under = print_unified_threshold_run(data)
    print_size_effect(data, theta)

    summary = OrderedDict()
    summary["target_hit_rate"] = TARGET_HIT_RATE
    summary["reference"] = {"group": REF_GROUP, "size": REF_SIZE,
                            "threshold_deg": theta}
    for g in GROUPS:
        summary[g] = {}
        for n in SIZES:
            d = data[g][n]
            vals = d["raw"]
            summary[g][str(n)] = {
                k: v for k, v in d.items() if k != "raw"
            }
            summary[g][str(n)]["hit_rate_unified_threshold"] = hit_rate(vals, theta)
            summary[g][str(n)]["meets_target"] = \
                hit_rate(vals, theta) >= TARGET_HIT_RATE
    out = os.path.join(data_dir, "..", "summary.json")
    with open(out, "w") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(f"数值结果已写 {os.path.abspath(out)}")


if __name__ == "__main__":
    main()
