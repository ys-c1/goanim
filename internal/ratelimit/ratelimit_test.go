package ratelimit

import (
	"math"
	"math/rand"
	"testing"

	"goanim/internal/model"
)

func TestAngularSpeeds(t *testing.T) {
	const dt = 1.0 / 30.0
	// 绕 x 轴每帧转 30 度 => 角速度应为 900 度/秒。
	a := model.NewPose(2)
	b := model.NewPose(2)
	b.Rot[0] = AxisAngle([3]float64{1, 0, 0}, 30*math.Pi/180)
	b.Rot[1] = AxisAngle([3]float64{0, 1, 0}, 15*math.Pi/180)
	got, err := AngularSpeeds(a, b, dt)
	if err != nil {
		t.Fatal(err)
	}
	if math.Abs(got-900) > 1e-9 {
		t.Fatalf("角速度测量错误: got %.6f want 900", got)
	}
}

func TestPartition(t *testing.T) {
	cases := []struct{ n, s int }{
		{59, 3}, {60, 3}, {59, 5}, {60, 5}, {6, 6},
	}
	for _, c := range cases {
		bounds, err := Partition(c.n, c.s)
		if err != nil {
			t.Fatal(err)
		}
		if len(bounds) != c.s || bounds[0][0] != 0 || bounds[c.s-1][1] != c.n {
			t.Fatalf("边界错误 n=%d s=%d: %v", c.n, c.s, bounds)
		}
		for k := 1; k < c.s; k++ {
			if bounds[k][0] != bounds[k-1][1] {
				t.Fatalf("分段不连续: %v", bounds)
			}
		}
	}
	if _, err := Partition(2, 3); err == nil {
		t.Fatal("段数超过帧间隔数应当报错")
	}
}

func TestAllocateHitsLimitAndOptimal(t *testing.T) {
	// 三段峰值各不同；最优解下每段 w_k*r_k 都恰好等于上限。
	speeds := []float64{100, 120, 150, 170, 300, 360, 150, 90, 80}
	const L = 180.0
	plan, err := Allocate(speeds, 1.0/30, L, 3)
	if err != nil {
		t.Fatal(err)
	}

	// 每段顶到上限：w_k * r_k == L。
	for k, seg := range plan.Segments {
		if got := seg.PeakDeg * plan.Rates[k]; math.Abs(got-L) > 1e-9 {
			t.Fatalf("第 %d 段未顶到上限: %.6f", k, got)
		}
	}
	// 单一时速率由全片峰值 360 决定：r = 0.5。
	if math.Abs(plan.UniformRate-0.5) > 1e-12 {
		t.Fatalf("单一时速率错误: got %.6f want 0.5", plan.UniformRate)
	}
	// 超限帧：仅峰值段两帧（300、360）超 180。
	over := 0
	for _, seg := range plan.Segments {
		over += seg.OverFrames
	}
	if over != 2 {
		t.Fatalf("超限帧数错误: got %d want 2", over)
	}
	if plan.DurationSegment >= plan.DurationUniform {
		t.Fatal("分段解必须严格短于单一时速率")
	}
	// 权重与缩短比例公式：1 - 平均峰值 / 全片峰值（等长分段）。
	// 三段峰值分别为 150、360、150。
	meanPeak := 0.0
	for _, seg := range plan.Segments {
		meanPeak += seg.PeakDeg
	}
	meanPeak /= 3
	wantReduction := 1 - meanPeak/360
	if math.Abs(plan.Reduction()-wantReduction) > 1e-12 {
		t.Fatalf("缩短比例错误: got %.6f want %.6f", plan.Reduction(), wantReduction)
	}
}

func TestOptimalityByRandomPerturbation(t *testing.T) {
	// 对最优解做随机扰动：只要保持可行（w_k*r_k <= L），总时长不可能更短。
	rng := rand.New(rand.NewSource(42))
	speeds := make([]float64, 30)
	for i := range speeds {
		speeds[i] = 50 + rng.Float64()*450
	}
	const L = 200.0
	plan, err := Allocate(speeds, 0.1, L, 5)
	if err != nil {
		t.Fatal(err)
	}
	best := plan.DurationSegment
	for trial := 0; trial < 20000; trial++ {
		T := 0.0
		feasible := true
		for _, seg := range plan.Segments {
			// 在 (0, L/w_k] 内随机取速率，保证可行。
			r := rng.Float64() * L / seg.PeakDeg
			if r <= 0 {
				feasible = false
				break
			}
			dk := float64(seg.EndFrame-seg.StartFrame) * 0.1
			T += dk / r
		}
		if feasible && T < best-1e-9 {
			t.Fatalf("存在更短可行解: %.9f < %.9f", T, best)
		}
	}
}

func TestCappedVariant(t *testing.T) {
	// 低峰值段的无约束速率会大于 1；只减速变体把它截到 1，时长不低于无约束解。
	speeds := []float64{60, 60, 300, 300}
	plan, err := Allocate(speeds, 0.1, 180, 2)
	if err != nil {
		t.Fatal(err)
	}
	if plan.Rates[0] <= 1 || plan.RatesCapped[0] != 1 {
		t.Fatalf("低峰值段应在只减速变体中截到 1: r=%.4f capped=%.4f",
			plan.Rates[0], plan.RatesCapped[0])
	}
	if plan.Rates[1] >= 1 || plan.RatesCapped[1] != plan.Rates[1] {
		t.Fatalf("高峰值段本就减速，两者应相等: r=%.4f capped=%.4f",
			plan.Rates[1], plan.RatesCapped[1])
	}
	if plan.DurationCapped < plan.DurationSegment {
		t.Fatal("只减速变体不可能比无约束解更短")
	}
}
