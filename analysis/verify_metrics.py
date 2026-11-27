# -*- coding: utf-8 -*-
"""核验：最大关节角度量 (L_inf) 与加权和度量对同一组候选的最近邻选择。

运行: python3 -I verify_metrics.py
误差向量 d = (d1, d2, d3)，分量为候选姿态相对查询姿态的各关节角度差绝对值（度）。
度量一  M(d) = max_j d_j
度量二  W(d) = sum_j w_j d_j,  w_j > 0, sum_j w_j = 1
"""

WEIGHT_SETS = {
    "uniform": (1 / 3, 1 / 3, 1 / 3),
    "importance": (0.5, 0.3, 0.2),  # 近端(根)关节最重要 -> 远端最次要
}

# 每组两个候选 A, B；B 都被构造成 L_inf 胜者 (M_B <= M_A)
GROUPS = {
    "G1_low_dispersion": {
        "A": (6.0, 5.0, 4.0),
        "B": (4.0, 3.0, 3.0),
    },
    "G2_spiky": {
        "A": (6.0, 0.0, 0.0),
        "B": (4.0, 4.0, 4.0),
    },
    "G3_borderline": {
        "A": (6.0, 2.0, 2.0),
        "B": (4.0, 4.0, 3.0),
    },
}


def linfty(d):
    return max(d)


def weighted(d, w):
    return sum(wj * dj for wj, dj in zip(w, d))


def rho(d, w):
    """离散比 rho = W / M，越接近 1 表示各关节误差越均匀（离散度越低）。"""
    return weighted(d, w) / linfty(d)


def spread(d):
    """相对极差 s = (M - d_min) / M，0 表示完全无离散。"""
    m = linfty(d)
    return (m - min(d)) / m


def main():
    for gname, cands in GROUPS.items():
        A, B = cands["A"], cands["B"]
        mA, mB = linfty(A), linfty(B)
        R = mB / mA
        print(f"=== {gname} ===")
        print(f"  A={A}  M_A={mA:g}   B={B}  M_B={mB:g}   R=M_B/M_A={R:.4f}")
        print(f"  L_inf winner: B (M_B={mB:g} < M_A={mA:g})")
        print(f"  spread s_A={spread(A):.4f}  s_B={spread(B):.4f}")
        for wname, w in WEIGHT_SETS.items():
            wA, wB = weighted(A, w), weighted(B, w)
            rA, rB = rho(A, w), rho(B, w)
            winner_w = "A" if wA < wB else ("B" if wB < wA else "tie")
            ok = R <= rA / rB
            print(f"  [{wname:10s}] w={tuple(round(x, 4) for x in w)}")
            print(f"    W_A={wA:.4f} W_B={wB:.4f} -> weighted winner={winner_w}")
            print(f"    rho_A={rA:.4f} rho_B={rB:.4f} rho_A/rho_B={rA / rB:.4f}")
            print(f"    exact condition R <= rho_A/rho_B : {R:.4f} <= {rA / rB:.4f} : "
                  f"{'PASS' if ok else 'FAIL'}")
            # 权重无关的低离散充分条件: s_A <= eps 且 R <= 1-eps，取 eps = s_A
            eps = spread(A)
            simple_ok = (eps >= spread(A) - 1e-12) and (R <= 1 - eps + 1e-12)
            print(f"    simple sufficient (eps=s_A={eps:.4f}): R <= 1-eps={1 - eps:.4f} : "
                  f"{'PASS' if simple_ok else 'FAIL (conservative bound does not fire)'}")
        print()

    # 最小反例断言（G2 在两组权重下都必须分歧）
    A, B = GROUPS["G2_spiky"]["A"], GROUPS["G2_spiky"]["B"]
    for wname, w in WEIGHT_SETS.items():
        assert linfty(B) < linfty(A), "L_inf must pick B"
        assert weighted(A, w) < weighted(B, w), f"weighted must pick A under {wname}"
    # G1 两组权重都一致选 B
    A, B = GROUPS["G1_low_dispersion"]["A"], GROUPS["G1_low_dispersion"]["B"]
    for w in WEIGHT_SETS.values():
        assert weighted(B, w) < weighted(A, w)
    # G3: 均匀权重分歧，重要性权重一致
    A, B = GROUPS["G3_borderline"]["A"], GROUPS["G3_borderline"]["B"]
    assert weighted(A, WEIGHT_SETS["uniform"]) < weighted(B, WEIGHT_SETS["uniform"])
    assert weighted(B, WEIGHT_SETS["importance"]) < weighted(A, WEIGHT_SETS["importance"])
    print("all assertions passed.")


if __name__ == "__main__":
    main()
