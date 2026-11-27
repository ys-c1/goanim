#!/usr/bin/env python3 -I
"""快照插值误差的独立交叉验证（不依赖 Go 实现，纯标准库）。

运行：python3 -I eval/python/crosscheck.py
约定与 Go 评测 internal/eval/snapshot.go 完全一致：
  - 固定轴旋转曲线，短弧 slerp，姿态夹角 = 短弧测地角（度）
  - 三帧中心差分 θ̂″=[θ(t+δ)-2θ(t)+θ(t-δ)]/δ²；下凸为正
  - 测地角距离误差界 e_max = h²M/16；h_max = sqrt(16ε/M)
"""
import math

RAD2DEG = 180.0 / math.pi
T = 1.0
DELTA = 1.0 / 120.0
TOL_DEG = 1.0
INTERVALS = [1.0 / 50.0, 1.0 / 25.0, 1.0 / 10.0]


# ---------- 四元数（与 internal/quat 同公式） ----------
def axis_angle(axis, ang):
    n = math.sqrt(sum(a * a for a in axis)) or 1.0
    h = 0.5 * ang
    s = math.sin(h) / n
    return (math.cos(h), axis[0] * s, axis[1] * s, axis[2] * s)


def slerp(a, b, u):
    if u <= 0.0:
        return a
    if u >= 1.0:
        return b
    d = sum(x * y for x, y in zip(a, b))
    if d < 0.0:
        b = tuple(-x for x in b)
        d = -d
    if d > 0.9995:
        q = tuple(a[i] + (b[i] - a[i]) * u for i in range(4))
        n = math.sqrt(sum(x * x for x in q))
        return tuple(x / n for x in q)
    theta = math.acos(d)
    s = math.sin(theta)
    return tuple(
        (a[i] * math.sin((1 - u) * theta) + b[i] * math.sin(u * theta)) / s
        for i in range(4)
    )


def angle(a, b):
    """短弧姿态夹角（弧度），atan2 形式，同 quat.Angle。"""
    diff = math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(4)))
    summ = math.sqrt(sum((a[i] + b[i]) ** 2 for i in range(4)))
    return 2.0 * math.atan2(diff, summ)


# ---------- 与 Go DefaultCurves 相同的四条曲线 ----------
PI2 = 2.0 * math.pi
CURVES = [
    ([1, 0, 0],
     lambda t: 0.6 * math.sin(PI2 * t) + 0.4 * t,
     lambda t: -0.6 * 4 * math.pi ** 2 * math.sin(PI2 * t)),
    ([0, 1, 0],
     lambda t: -0.5 * math.sin(2 * PI2 * t) + 0.25,
     lambda t: 0.5 * 16 * math.pi ** 2 * math.sin(2 * PI2 * t)),
    ([0, 0, 1],
     lambda t: 1.2 * t * t,
     lambda t: 2.4),
    ([1, 1, 1],
     lambda t: 0.3 * math.sin(3 * PI2 * t),
     lambda t: -0.3 * 36 * math.pi ** 2 * math.sin(3 * PI2 * t)),
]


def ground_truth(t):
    return [axis_angle(ax, ang(t)) for ax, ang, _ in CURVES]


def max_analytic_d2():
    return max(abs(d2(T * k / 200000))
               for _, _, d2 in CURVES for k in range(200001))


def max_estimated_d2():
    grid = round(T / DELTA)
    m = 0.0
    for _, ang, _ in CURVES:
        for k in range(1, grid):
            t = k * DELTA
            v = (ang(t + DELTA) - 2 * ang(t) + ang(t - DELTA)) / DELTA ** 2
            m = max(m, abs(v))
    return m


def snapshot_pose(snaps, h, t):
    if t <= 0.0:
        return snaps[0]
    k = min(int(t / h), len(snaps) - 2)
    u = (t - k * h) / h
    return [slerp(snaps[k][j], snaps[k + 1][j], u)
            for j in range(len(snaps[0]))]


def evaluate(h, m_ana, m_est):
    n = round(T / h)
    snaps = [ground_truth(k * h) for k in range(n + 1)]
    grid = round(T / DELTA)
    max_err = 0.0
    total = 0.0
    for k in range(1, grid):
        t = k * DELTA
        gt, sp = ground_truth(t), snapshot_pose(snaps, h, t)
        errs = [angle(gt[j], sp[j]) * RAD2DEG for j in range(len(gt))]
        max_err = max(max_err, max(errs))
        total += sum(errs) / len(errs)
    return {
        "h": h,
        "max": max_err,
        "mean": total / (grid - 1),
        "pred_ana": h ** 2 * m_ana / 16 * RAD2DEG,
        "pred_est": h ** 2 * m_est / 16 * RAD2DEG,
        "pass": max_err <= TOL_DEG,
    }


def main():
    m_ana, m_est = max_analytic_d2(), max_estimated_d2()
    print("M 解析=%.6f  差分=%.6f  偏差 %.4f%%"
          % (m_ana, m_est, 100 * (m_est - m_ana) / m_ana))
    hmax_ana = math.sqrt(16 * math.radians(TOL_DEG) / m_ana)
    hmax_est = math.sqrt(16 * math.radians(TOL_DEG) / m_est)
    print("h_max 解析=%.4fs  差分=%.4fs" % (hmax_ana, hmax_est))
    rows = [evaluate(h, m_ana, m_est) for h in INTERVALS]
    for r in rows:
        print("h=%.4f 实测max=%.5f° mean=%.5f° 界(解析)=%.5f° 界(差分)=%.5f° %s"
              % (r["h"], r["max"], r["mean"], r["pred_ana"], r["pred_est"],
                 "通过" if r["pass"] else "★超差★"))
    # 与 Go 结果的硬编码容差核对（Go: 0.15223 / 0.58985 / 3.54272 度）。
    go_vals = [0.15223, 0.58985, 3.54272]
    for r, go in zip(rows, go_vals):
        assert abs(r["max"] - go) < 2e-4, (r["h"], r["max"], go)
    print("与 Go 评测偏差 < 2e-4 度：一致 OK")


if __name__ == "__main__":
    main()
