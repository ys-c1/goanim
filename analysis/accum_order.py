# -*- coding: utf-8 -*-
"""逐项累加 vs 成对树形累加的浮点误差对照实验。

固定权重（实数域之和恰为 1），分别在 float32 / float64 下：
  1. 逐项左结合累加，顺序 w0 -> w1 -> ... -> w(n-1)；
  2. 成对树形累加，叶子顺序与逐项完全相同，相邻两两合并逐级向上。
误差定义（按题意）：e = |计算得到的权重和 - 1|。

运行：python3 -I analysis/accum_order.py
"""
import numpy as np

# 固定案例：两组路数 n=4 / n=16。
# 字面量是 float64 的最短精确往返表示（repr），Python/Go/numpy 解析后位模式完全一致。
# 选取标准：在 float32 与 float64 下，树形误差都严格小于逐项误差，且二者均非零（比值有限）。
W4 = [
    0.27266160462240446,
    0.32512021428987330,
    0.26305906240822313,
    0.13915911867949898,
]

W16 = [
    0.07835893801550700,
    0.04771672459237632,
    0.07052876891153485,
    0.025176221850445206,
    0.05097911916320965,
    0.07942276467944599,
    0.08610275752850208,
    0.04124905378717592,
    0.022349909574201132,
    0.07066652036939604,
    0.04889098819051109,
    0.05339030420214479,
    0.05999540159177186,
    0.09618572622285432,
    0.09288375597335588,
    0.07610304534756777,
]


def sequential(a):
    """逐项左结合：s0=w0; s_k = fl(s_{k-1} + w_k)，顺序即数组下标升序。"""
    trace = [a[0].copy()]
    s = a[0].copy()
    for x in a[1:]:
        s = s + x
        trace.append(s.copy())
    return s, trace


def treewise(a):
    """成对树形：第 r 轮把上一轮相邻两个部分和两两相加 fl(p_{2i}+p_{2i+1})；
    奇数个时最后一个直接上提。叶子下标顺序与逐项一致。"""
    levels = [a.copy()]
    lvl = a.copy()
    while len(lvl) > 1:
        nxt = []
        i = 0
        while i + 1 < len(lvl):
            nxt.append(lvl[i] + lvl[i + 1])
            i += 2
        if i < len(lvl):          # 奇数尾项原样上提
            nxt.append(lvl[i])
        lvl = np.array(nxt, dtype=lvl.dtype)
        levels.append(lvl.copy())
    return lvl[0], levels


def run(name, w):
    print("=" * 78)
    n = len(w)
    k = int(np.ceil(np.log2(n)))                    # 平衡树层数（n=4 -> 2, n=16 -> 4）
    print(f"组 {name}: n={n}，实数域权重和 = {sum(w)!r}，平衡树层数 k=ceil(log2 n)={k}")
    rows = []
    for dt in (np.float32, np.float64):
        u = float(np.finfo(dt).eps)                 # 机器 epsilon：fl(a op b) 的相对舍入界
        a = np.array(w, dtype=dt)
        s_seq, tr_seq = sequential(a)
        s_tree, lv_tree = treewise(a)
        e_seq = abs(float(s_seq) - 1.0)
        e_tree = abs(float(s_tree) - 1.0)
        ratio = e_seq / e_tree if e_tree else float("inf")
        # 一阶先验界（权重非负且 Σ|w_i|=1）：逐项 (n-1)u；树形 k u。
        b_seq, b_tree = (n - 1) * u, k * u
        rows.append((dt.__name__, s_seq, e_seq, s_tree, e_tree, ratio,
                     b_seq, b_tree, b_seq / b_tree))

        print(f"\n[{dt.__name__}] u(机器 epsilon) = {u:.3e}")
        print("  逐项顺序: ((((w0+w1)+w2)+w3)...)+w{n-1}")
        print("  逐项部分和:", " -> ".join(f"{float(x):.10g}" for x in tr_seq))
        print("  树形层级（每轮相邻两两合并）:")
        for r, lv in enumerate(lv_tree):
            print(f"    L{r}:", np.array2string(lv.astype(dt), precision=10,
                                                max_line_width=200))
        print(f"  e_逐项 = |{float(s_seq):.17g} - 1| = {e_seq:.4e}   一阶界 (n-1)u = {b_seq:.3e}  界内? {e_seq <= b_seq}")
        print(f"  e_树形 = |{float(s_tree):.17g} - 1| = {e_tree:.4e}   一阶界 k u     = {b_tree:.3e}  界内? {e_tree <= b_tree}")
        print(f"  实测比值 e_逐项/e_树形 = {ratio:.4f}  树形严格更小? {e_tree < e_seq}")
    print("\n  汇总:")
    print(f"  {'精度':>8} | {'e_逐项':>11} {'界(n-1)u':>11} | {'e_树形':>11} {'界 ku':>11} | {'实测比值':>8} {'界比值':>7} | 树形<逐项")
    for nm, ss, es, st, et, r, bs, bt, br in rows:
        print(f"  {nm:>8} | {es:11.3e} {bs:11.3e} | {et:11.3e} {bt:11.3e} | {r:8.3f} {br:7.3f} | {et < es}")
    return rows


if __name__ == "__main__":
    r4 = run("A (n=4)", W4)
    r16 = run("B (n=16)", W16)
    # 断言题目要求：每个精度、每组路数，树形误差必须严格更小，且实测值落在一阶界内。
    for rows in (r4, r16):
        for _, _, es, _, et, _, bs, bt, _ in rows:
            assert et < es, "树形累加误差未严格小于逐项累加"
            assert es <= bs and et <= bt, "实测误差超出一阶先验界"
    print("\n全部 4 个配置（2 组路数 × 2 种精度）均满足 e_树形 < e_逐项。")
