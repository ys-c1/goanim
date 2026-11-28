package main

import (
	"math"
	"testing"
)

func TestResidualFormulaAndCondition(t *testing.T) {
	for _, g := range []group{
		{Name: "G1", P: 3, Q: 2},
		{Name: "G2", P: 5, Q: 4},
		{Name: "G3", P: 8, Q: 5},
	} {
		r := run(g)
		wantDirect := frac(float64(g.P)/float64(g.Q)) * n
		if math.Abs(r.DirectFrames-wantDirect) > 1e-12 {
			t.Errorf("%s 直接错位 = %.4f 帧, 公式给 %.4f", g.Name, r.DirectFrames, wantDirect)
		}
		// 对齐组端点闭合残差为零，当且仅当既约分母 q 整除 N
		if r.DenomDividesN {
			if r.AlignedFrames != 0 || r.AlignedTimeS != 0 || r.AlignedCycles != 0 {
				t.Errorf("%s q|N 时对齐残差应为零, 实际 %+v", g.Name, r)
			}
		} else {
			// G3 r=8/5, N=12：j(N)=19.2，欠口 {rN}=0.2 输出帧 = 0.2/19.2 周期
			if math.Abs(r.AlignedFrames-0.2) > 1e-12 ||
				math.Abs(r.AlignedTimeS-0.2*dt) > 1e-12 ||
				math.Abs(r.AlignedCycles-0.2/19.2) > 1e-12 {
				t.Errorf("%s 残留数值不符: %+v", g.Name, r)
			}
		}
		// 斜率：帧索引 1→r，时间 1→1/r
		if math.Abs(r.SlopeIndex[1]-float64(g.P)/float64(g.Q)) > 1e-12 ||
			math.Abs(r.SlopeTime[1]-float64(g.Q)/float64(g.P)) > 1e-12 {
			t.Errorf("%s 相位映射斜率错误: %+v", g.Name, r.SlopeIndex)
		}
	}
}

func TestAlignedPoseDifferenceVanishes(t *testing.T) {
	const denseKeyTol = 1e-6 // 256 关键帧线性插值带来的数值容差
	for _, g := range []group{
		{Name: "G1", P: 3, Q: 2},
		{Name: "G2", P: 5, Q: 4},
		{Name: "G3", P: 8, Q: 5},
	} {
		r := run(g)
		if got := maxOf(r.B.InputPairMax); got > denseKeyTol {
			t.Errorf("%s 对齐组逐帧姿态差应≈0, max=%.6e", g.Name, got)
		}
		if got := maxOf(r.A.InputPairMax); got < 0.1 {
			t.Errorf("%s 直接组应存在显著错位, max=%.6e", g.Name, got)
		}
	}
}
