package traj

import (
	"math"
	"testing"
)

// 轴向往复椭圆：两个波瓣各进出 dmax、dmin 一次，共 8 个横截临界点（外 4 内 4）。
func TestCenterEllipseCriticals(t *testing.T) {
	tr := CenterEllipse()
	outer := FindCriticals(tr, R1+R2, KindFullyExtended, 4096)
	inner := FindCriticals(tr, math.Abs(R1-R2), KindFoldedBack, 4096)
	cs := append(append([]Critical{}, outer...), inner...)
	if len(cs) != 8 || len(outer) != 4 || len(inner) != 4 {
		t.Fatalf("T1 应有 8 个临界点（外 4 内 4），得到 外=%d 内=%d", len(outer), len(inner))
	}
	for _, c := range cs {
		if !c.Transversal {
			t.Fatalf("T1 临界点 t=%v 应为横截穿越", c.T)
		}
		if math.Abs(c.Dist-(R1+R2)) > 1e-6 && math.Abs(c.Dist-math.Abs(R1-R2)) > 1e-6 {
			t.Fatalf("临界点距离 %v 不满足重合条件", c.Dist)
		}
	}
	// 解析校验：最近点 0.02 < dmin=1，最远点 3.4 > dmax=3，边界均被穿越。
	dMin, dMax := math.Inf(1), 0.0
	for i := 0; i <= 100000; i++ {
		d := math.Sqrt(tr.Dist2(float64(i) / 100000))
		dMin = math.Min(dMin, d)
		dMax = math.Max(dMax, d)
	}
	if dMin >= math.Abs(R1-R2) || dMax <= R1+R2 {
		t.Fatalf("T1 距离范围 [%.4f, %.4f] 未同时跨越 dmin、dmax", dMin, dMax)
	}
}

// 单峰近根往复：最远 1.15 < dmax，最近 0.02 < dmin，仅 2 个对折横截临界点。
func TestShiftedEllipseCriticals(t *testing.T) {
	tr := ShiftedEllipse()
	outer := FindCriticals(tr, R1+R2, KindFullyExtended, 4096)
	inner := FindCriticals(tr, math.Abs(R1-R2), KindFoldedBack, 4096)
	if len(outer) != 0 {
		t.Fatalf("T2 不应触及 dmax，得到 %d 个", len(outer))
	}
	if len(inner) != 2 {
		t.Fatalf("T2 应有 2 个对折临界点，得到 %d 个", len(inner))
	}
	dMax, dMin := 0.0, math.Inf(1)
	for i := 0; i <= 100000; i++ {
		d := math.Sqrt(tr.Dist2(float64(i) / 100000))
		dMax = math.Max(dMax, d)
		dMin = math.Min(dMin, d)
	}
	if dMax >= R1+R2 {
		t.Fatalf("T2 最远 %.4f 应小于 dmax=3", dMax)
	}
	if dMin >= math.Abs(R1-R2) {
		t.Fatalf("T2 最近 %.4f 应小于 dmin=1，否则不会横截穿越", dMin)
	}
}

// 相切轨迹：d(t) 恰好触及阈值但不变号，求根器不能漏报也不能误报为穿越。
func TestTangentRoot(t *testing.T) {
	tr := Trajectory{
		Period: 1,
		Dist2:  func(t float64) float64 { d := 2 + (t-0.5)*(t-0.5); return d * d }, // d 在 t=0.5 相切于 2
	}
	cs := FindCriticals(tr, 2, KindFullyExtended, 4096)
	if len(cs) != 1 || cs[0].Transversal || math.Abs(cs[0].T-0.5) > 1e-6 {
		t.Fatalf("相切点检测错误: %+v", cs)
	}
}
