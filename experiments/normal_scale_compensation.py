#!/usr/bin/env python3
"""非均匀缩放下法线变换的偏差、补偿与残留实验。

对应实验记录 experiments/normal_scale_compensation.md。

对照约定:
  S = diag(sx, sy[, sz])  缩放矩阵(对角,正)
  几何法线(正确):  n_g = normalize(S^-T n) = normalize(S^-1 n)   (S 对角)
  朴素(错误)做法:  n_a = normalize(S n)                          (把法线当普通向量)
  补偿做法:        n_c = normalize(C S n),  C = diag(c_i) 逐轴补偿系数

只用标准库,角度单位为度。
"""

import math

THRESHOLD_DEG = 0.01  # 补偿后夹角阈值


def norm2(v):
    return math.sqrt(sum(x * x for x in v))


def normalize(v):
    n = norm2(v)
    return tuple(x / n for x in v)


def angle_deg(u, v):
    """两向量夹角(度),数值稳定版本: atan2(|u x v|, u . v)"""
    if len(u) == 2:
        cross = u[0] * v[1] - u[1] * v[0]
    else:
        cross = norm2((
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ))
    dot = sum(a * b for a, b in zip(u, v))
    return math.degrees(math.atan2(cross, dot))


def diag_mul(d, v):
    return tuple(a * b for a, b in zip(d, v))


# ---------------------------------------------------------------- 第一部分
# 缩放后法线 = 原法线乘缩放矩阵的逆转置;朴素做法的偏离角及其随轴比的增长。

def part1(sx, sy, samples=720001):
    """扫描 phi in [0, 2pi),返回朴素做法的最大偏离角与闭式解."""
    k = max(sx, sy) / min(sx, sy)
    closed = math.degrees(math.asin((k * k - 1.0) / (k * k + 1.0)))
    best = (-1.0, None)
    for i in range(samples):
        phi = 2.0 * math.pi * i / (samples - 1)
        n = (math.cos(phi), math.sin(phi))
        n_geo = normalize((n[0] / sx, n[1] / sy))   # S^-T n
        n_naive = normalize((n[0] * sx, n[1] * sy))  # S n
        dev = angle_deg(n_geo, n_naive)
        if dev > best[0]:
            best = (dev, math.degrees(phi))
    return closed, best


# ---------------------------------------------------------------- 第二部分
# 反解逐轴补偿系数 c_i = lambda / s_i^2,验证补偿后夹角低于阈值。

def solve_compensation(sx, sy):
    """由 n=e1, n=e2 两个法线方向反解 C(取 lambda=1): c_i = 1/s_i^2."""
    return (1.0 / (sx * sx), 1.0 / (sy * sy))


def part2(sx, sy, samples=720001):
    c = solve_compensation(sx, sy)
    worst = -1.0
    for i in range(samples):
        phi = 2.0 * math.pi * i / (samples - 1)
        n = (math.cos(phi), math.sin(phi))
        n_geo = normalize((n[0] / sx, n[1] / sy))
        n_comp = normalize(diag_mul(c, (n[0] * sx, n[1] * sy)))
        worst = max(worst, angle_deg(n_geo, n_comp))
    return c, worst


# ---------------------------------------------------------------- 第三部分
# 单曲面(圆柱)上拟合补偿系数 -> 轴方向系数不可辨识;
# 同一组系数搬到双曲面(单叶双曲面)上产生残留偏差。

def fit_on_cylinder(sx, sy, sz, samples=360001):
    """在圆柱 x^2+y^2=1(轴为 z)上拟合 C。

    圆柱法线 n=(cos phi, sin phi, 0),z 分量恒为 0,
    因此 c_x, c_y 可解,c_z 完全不可辨识 —— 取 c_z = 1(不修正)。
    """
    cx, cy = solve_compensation(sx, sy)
    # 验证:用 (cx, cy, 1) 在圆柱上补偿,残差应为 0
    worst = -1.0
    for i in range(samples):
        phi = 2.0 * math.pi * i / (samples - 1)
        n = (math.cos(phi), math.sin(phi), 0.0)
        s = (sx, sy, sz)
        n_geo = normalize(diag_mul(tuple(1.0 / x for x in s), n))
        n_comp = normalize(diag_mul((cx, cy, 1.0), diag_mul(s, n)))
        worst = max(worst, angle_deg(n_geo, n_comp))
    return (cx, cy, 1.0), worst


def hyperboloid_residual(c_fit, s, z_samples=20001, dir_samples=721, z_max=50.0):
    """单叶双曲面 x^2 + y^2 - z^2 = 1 上的残留偏差。

    法线(未归一)取梯度方向 n = (x, y, -z),x^2+y^2 = 1+z^2。
    扫描 z in [-z_max, z_max] 与子午方向 beta:x=sqrt(1+z^2)cos(beta), y=sqrt(1+z^2)sin(beta)。
    """
    s_inv = tuple(1.0 / x for x in s)
    worst = (-1.0, None)
    for iz in range(z_samples):
        z = -z_max + 2.0 * z_max * iz / (z_samples - 1)
        r = math.sqrt(1.0 + z * z)
        for ib in range(dir_samples):
            beta = 2.0 * math.pi * ib / dir_samples
            n = (r * math.cos(beta), r * math.sin(beta), -z)
            n_geo = normalize(diag_mul(s_inv, n))
            n_comp = normalize(diag_mul(c_fit, diag_mul(s, n)))
            dev = angle_deg(n_geo, n_comp)
            if dev > worst[0]:
                worst = (dev, (z, math.degrees(beta)))
    return worst


def main():
    print("=" * 72)
    print("第一部分:朴素做法(S·n)相对几何法线(S^-T·n)的偏离角")
    print("闭式: theta_max = arcsin((k^2-1)/(k^2+1)), k = 轴比(大/小), phi=45° 处取到")
    ratios = [(1.0, 2.0), (2.0, 1.0), (1.0, 3.0)]
    for sx, sy in ratios:
        closed, (dev, phi) = part1(sx, sy)
        print(f"  轴比 {sx:.0f}:{sy:.0f}  扫描最大偏离 {dev:8.4f}° (phi={phi:6.2f}°)  "
              f"闭式 {closed:8.4f}°")

    print("=" * 72)
    print(f"第二部分:逐轴补偿系数 c_i = 1/s_i^2,补偿后最大夹角(阈值 {THRESHOLD_DEG}°)")
    for sx, sy in ratios:
        c, worst = part2(sx, sy)
        ok = "通过" if worst < THRESHOLD_DEG else "未通过"
        print(f"  轴比 {sx:.0f}:{sy:.0f}  c=({c[0]:.4f}, {c[1]:.4f})  "
              f"补偿后最大夹角 {worst:.3e}°  [{ok}]")

    print("=" * 72)
    print("第三部分:单曲面拟合 -> 双曲面残留")
    # 三维缩放取 1:2:2(在 1:2 轴比所在平面之外,z 轴同样被放大 2 倍)
    s = (1.0, 2.0, 2.0)
    c_fit, cyl_worst = fit_on_cylinder(*s)
    print(f"  圆柱(单曲面)上拟合得 C = ({c_fit[0]:.4f}, {c_fit[1]:.4f}, {c_fit[2]:.4f})"
          f"  —— c_z 不可辨识,取 1")
    print(f"  该 C 在圆柱上复核:最大残差 {cyl_worst:.3e}°(补偿对单曲面精确有效)")
    (res, where) = hyperboloid_residual(c_fit, s)
    print(f"  同一 C 用于单叶双曲面 x^2+y^2-z^2=1:最大残留偏差 {res:.4f}°"
          f"  (z={where[0]:.3f}, beta={where[1]:.1f}°)")
    # 参照:被遗漏的 z 方向本身就是一个 k=2 的二维问题
    k = s[2] / s[0]
    ref = math.degrees(math.asin((k * k - 1.0) / (k * k + 1.0)))
    print(f"  参照:z 方向对应的二维最大偏角 arcsin((k^2-1)/(k^2+1)) = {ref:.4f}°")

    print("=" * 72)
    print("汇总表(偏角单位:度)")
    print(f"  {'轴比':<8}{'补偿前最大偏角':>14}{'补偿后最大偏角':>16}")
    for sx, sy in ratios:
        closed, _ = part1(sx, sy)
        _, worst = part2(sx, sy)
        print(f"  {sx:.0f}:{sy:.0f}     {closed:>14.4f}{worst:>16.3e}")
    print(f"  双曲面残留偏差(缩放 1:2:2,补偿系数来自单曲面拟合): {res:.4f}°")


if __name__ == "__main__":
    main()
