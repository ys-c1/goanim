package main

import (
	"math"
	"testing"
)

// 核心结论的回归测试：
//  1. f32 累加时刻的相对误差随步数线性增长（增长率 ∝ 机器精度 u）；
//  2. 序号乘步长的相对误差始终在 u 量级、不随步数增长；
//  3. 累加漂移的主导项可用逐 2 的幂区间模型解析预测。
func TestAccumulationGrowsIndexedDoesNot(t *testing.T) {
	const (
		dt = "0.016"
		P  = 1.0
	)
	a := simulate("f32", dt, 60, P)
	b := simulate("f32", dt, 600, P)

	// 累加：相对误差按步数线性放大，60s→600s 应约 ×10（实测 ×10.04）。
	ratio := b.relAcc / a.relAcc
	if ratio < 8 || ratio > 12 {
		t.Fatalf("累加相对误差应近似随步数线性增长，比值=%.3f", ratio)
	}
	// 增长率与 u 挂钩：rel/u ≈ 0.2·(n+1)/2 = 0.1·n（由浮点求和的经典界 (n+1)/2·u，
	// 而逐 binade 的恒定偏置实测只取到该界的约 0.2 倍）。
	if got, want := b.relAcc/b.u, 0.1*float64(b.n); math.Abs(got-want)/want > 0.2 {
		t.Fatalf("rel_acc/u=%.1f，期望≈0.1n=%.1f", got, want)
	}

	// 序号法：相对误差不超过 u 的几倍，且不随 n 增长。
	if b.relIdx > 2*b.u || a.relIdx > 2*b.u {
		t.Fatalf("序号法相对误差应停留在 u 量级: 60s=%.3e 600s=%.3e u=%.3e",
			a.relIdx, b.relIdx, b.u)
	}
	if b.relIdx > 2*a.relIdx && a.relIdx > 1e-9 {
		t.Fatalf("序号法相对误差不应增长: 60s=%.3e 600s=%.3e", a.relIdx, b.relIdx)
	}
}

func TestDriftModel(t *testing.T) {
	const P = 1.0
	for _, dt := range []string{"0.016", "0.033"} {
		r := simulate("f32", dt, 600, P)
		meas := f64(r.eAcc)
		pred := predictDriftF32(dt, 600)
		if rel := math.Abs(pred-meas) / math.Abs(meas); rel > 0.02 {
			t.Fatalf("dt=%s 漂移模型误差 %.2f%% 过大: pred=%g meas=%g", dt, rel*100, pred, meas)
		}
	}
}

func TestPhaseDifferenceReported(t *testing.T) {
	// 固定步长、f32：10 分钟相位差应在毫秒到几十毫秒量级可观测。
	got16 := simulate("f32", "0.016", 600, 1.0).phaseSigned
	got33 := simulate("f32", "0.033", 600, 1.0).phaseSigned
	if math.Abs(got16) < 1e-3 || math.Abs(got16) > 0.3 {
		t.Fatalf("16ms 10min 相位差应可见: %g s", got16)
	}
	if math.Abs(got33) < 1e-3 || math.Abs(got33) > 0.3 {
		t.Fatalf("33ms 10min 相位差应可见: %g s", got33)
	}
	if math.Abs(got33) >= math.Abs(got16) {
		t.Fatalf("长步长的相位差通常小于短步长: 16ms=%g 33ms=%g", got16, got33)
	}
	// f64 下应可忽略。
	if got := simulate("f64", "0.016", 600, 1.0).phaseSigned; math.Abs(got) > 1e-9 {
		t.Fatalf("f64 相位差应可忽略: %g s", got)
	}
}
