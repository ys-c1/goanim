# -*- coding: utf-8 -*-
"""
朝向约束（绕竖轴 yaw 对齐目标方向）与贴地约束（足底法线对齐地面法线）的
相容性分析与折中角数值验证。

约定：右手世界系，z 轴为竖轴；地面法线 n，角色初始前向 f0、初始上向 u0；
仅允许绕竖轴 R(theta) 的 yaw 旋转。角度输出统一为度并归一化到 [0, 360)。
"""
import math

RAD = math.pi / 180.0


def wrap360(deg):
    r = deg % 360.0
    if r >= 360.0 - 1e-9:   # 浮点残差吸回 0，严格落在 [0,360)
        r = 0.0
    return r


def rot_z(v, theta):
    c, s = math.cos(theta), math.sin(theta)
    x, y, z = v
    return (c * x - s * y, s * x + c * y, z)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(v):
    return math.sqrt(dot(v, v))


def target_dir(azimuth_deg, elevation_deg):
    a, e = azimuth_deg * RAD, elevation_deg * RAD
    return (math.cos(e) * math.cos(a),
            math.cos(e) * math.sin(a),
            math.sin(e))


def angle_deg(a, b):
    return math.acos(max(-1.0, min(1.0, dot(a, b) / (norm(a) * norm(b))))) / RAD


# ---------- 闭式解 ----------
def compromise_yaw(d, f0):
    """最小朝向偏差的折中 yaw：把 f0 转到 d 的水平投影方向。"""
    return wrap360((math.atan2(d[1], d[0]) - math.atan2(f0[1], f0[0])) / RAD)


def facing_residual(d, theta, f0):
    """折中后前向与目标方向的夹角（朝向偏差）。"""
    return angle_deg(rot_z(f0, theta * RAD), d)


# ---------- 场景参数 ----------
n = (0.0, 0.0, 1.0)      # 水平地面法线 = 竖轴
u0 = (0.0, 0.0, 1.0)     # 直立角色，上向与竖轴重合
f0 = (1.0, 0.0, 0.0)     # 初始前向
H = 4.0                  # 髋高（格），离地误差按格计
LIMIT = 2.0              # 贴地误差阈值（两格，严格超过才标注）

# 每行: (参考朝向当前 yaw r, 目标方位 α, 目标仰角 ε)
groups = {
    "A 水平目标（相容组）": [
        (10, 0, 0),
        (90, 215, 0),
        (180, 330, 0),
        (300, 90, 0),
    ],
    "B 带仰角目标（不相容组）": [
        (0, 40, 30),
        (150, 120, -45),
        (100, 250, 60),
        (300, 300, 75),
    ],
}

print("=" * 116)
print("场景: n = u0 = (0,0,1), f0 = (1,0,0), 髋高 H = %.0f 格, 贴地阈值 = 严格超过 %.0f 格" % (H, LIMIT))
print("=" * 116)

for gname, rows in groups.items():
    print("\n### %s" % gname)
    print("%8s %7s %5s %8s %6s %10s %10s %9s %12s %s" % (
        "参考yaw r", "方位α", "仰角ε", "β=∠d,n", "相容性",
        "折中角θ*", "剩余角ρ", "偏差δ*", "精确对齐离地", "标注"))
    for r, az, el in rows:
        d = target_dir(az, el)
        beta = angle_deg(d, n)
        compatible = abs(beta - 90.0) < 1e-9
        theta = compromise_yaw(d, f0)
        rho = wrap360(theta - r)                 # 参考朝向到折中朝向的剩余 yaw
        delta = facing_residual(d, theta, f0)
        lift_exact = H * (1.0 - math.cos(delta * RAD))  # 精确对齐的最小离地（格）
        flag = "★超两格" if lift_exact > LIMIT else ""
        print("%7d° %6d° %4d° %7.2f° %6s %10.2f° %10.2f° %8.2f° %10.3f格 %s" % (
            r, az, el, beta, "相容" if compatible else "不相容",
            theta, rho, delta, lift_exact, flag))

        # ---- 交叉校验 ----
        f_rot = rot_z(f0, theta * RAD)
        horiz = (d[0], d[1], 0.0)
        hn = norm(horiz)
        if hn > 1e-12:
            horiz = tuple(x / hn for x in horiz)
            assert norm(tuple(f_rot[i] - horiz[i] for i in range(3))) < 1e-9
        assert abs(delta - abs(el)) < 1e-9
        if compatible:
            assert abs(dot(f_rot, d) - 1.0) < 1e-9
        # 暴力扫描：θ* 必须是朝向偏差的全局最小点
        best_d = min(angle_deg(rot_z(f0, k * 0.05 * RAD), d) for k in range(7200))
        assert abs(best_d - delta) < 1e-6
        # 剩余角区间
        assert 0.0 <= rho < 360.0

# ---------- 通用情形：斜坡地面（n 与竖轴不重合），数值扫描证明无解 ----------
print("\n" + "=" * 116)
print("通用情形校验: 20° 斜坡, n 偏离竖轴; 对 θ 全周扫描求两约束残差最小值")
print("=" * 116)
slope = 20 * RAD
n_slope = (0.0, math.sin(slope), math.cos(slope))
d_h = target_dir(60, 0)  # 水平目标，本身垂直于竖轴
best, best_t = float("inf"), 0.0
for k in range(36000):
    t = k * 0.01 * RAD
    e1 = 1.0 - dot(rot_z(f0, t), d_h)          # 朝向约束残差（0 为完全对齐）
    e2 = 1.0 - dot(rot_z(u0, t), n_slope)      # 贴地约束残差（0 为完全贴地）
    e = e1 * e1 + e2 * e2
    if e < best:
        best, best_t = e, t / RAD
print("最优 θ = %.2f°, 残差平方和 = %.3e (>0 => 任何 yaw 都无法同时满足两约束)" % (best_t, best))
print("该 θ 下朝向偏差 = %.4f°, 贴地偏差 = %.4f° (= 坡度, 无法靠 yaw 消除)" % (
    facing_residual(d_h, best_t, f0),
    angle_deg(rot_z(u0, best_t * RAD), n_slope)))

# ---------- 不相容性的代数佐证 ----------
print("\n代数条件: 朝向约束要求 d·u0 = 0; 水平地面直立角色 u0 = n 时即 d·n = 0 <=> β = 90°")
for az, el in [(0, 0), (40, 30), (300, 75)]:
    d = target_dir(az, el)
    print("  ε=%3d°: d·u0 = %+.4f%s" % (
        el, dot(d, u0), "" if abs(dot(d, u0)) < 1e-12 else "  (非零 => 朝向方程对 θ 无解)"))
