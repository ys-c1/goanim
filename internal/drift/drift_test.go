package drift

import (
	"math"
	"testing"

	"goanim/internal/quat"
)

// TestAttitudeAngle 确认漂移用的是姿态旋转角（2·acos|a·b|），
// 而不是 quat.Angle（后者是四元数作为 4 维向量的夹角，等于旋转角的一半）。
func TestAttitudeAngle(t *testing.T) {
	q := quat.Q{W: math.Cos(math.Pi / 4), Z: math.Sin(math.Pi / 4)} // 绕 z 轴 90°
	got := AttitudeAngle(quat.Identity(), q) * 180 / math.Pi
	if math.Abs(got-90) > 1e-9 {
		t.Fatalf("AttitudeAngle = %.6f°, 期望 90°", got)
	}
	if half := quat.Angle(quat.Identity(), q) * 180 / math.Pi; math.Abs(half-45) > 1e-9 {
		t.Fatalf("前提变了：quat.Angle 不再返回半角（%.6f°）", half)
	}
}

// TestQuantizerIdempotentOnGrid：最近点量化对网格点是恒等映射，
// 这正是“定点数据连续压缩会饱和”的底层原因。
func TestQuantizerIdempotentOnGrid(t *testing.T) {
	qz := NewQuantizer(12, Nearest, 0)
	q := quat.Q{W: 1, X: 0.5, Y: 0.25, Z: 0}.Normalize()
	once := qz.Quant(q)
	twice := qz.Quant(once)
	for _, c := range [][2]float64{
		{once.W, twice.W}, {once.X, twice.X}, {once.Y, twice.Y}, {once.Z, twice.Z},
	} {
		if c[0] != c[1] {
			t.Fatalf("最近点量化在第二次后仍在移动: %v → %v", once, twice)
		}
	}
}

func build() [][]quat.Q { return BuildClip() }

// TestDitherSqrtScaling：误差独立、零均值时，RMS 应贴住 E1·√n。
func TestDitherSqrtScaling(t *testing.T) {
	s := Chain(build(), 100, NewQuantizer(12, Dither, 0xC0FFEE))
	e1 := s[0].RMSDeg
	for _, n := range []int{10, 100} {
		sqrt := e1 * math.Sqrt(float64(n))
		lin := e1 * float64(n)
		m := s[n-1].RMSDeg
		if math.Abs(m-sqrt) >= math.Abs(m-lin) {
			t.Fatalf("n=%d: 实测 %.4f 离 √n 预测 %.4f 比 n 预测 %.4f 更远", n, m, sqrt, lin)
		}
		if dev := math.Abs(m/sqrt - 1); dev > 0.10 {
			t.Fatalf("n=%d: 实测偏离 √n 预测 %.1f%%，超过 10%%", n, dev*100)
		}
	}
	if p := Exponent(s, 10, 100); math.Abs(p-0.5) > 0.08 {
		t.Fatalf("Dither log-log 斜率 %.3f，应≈0.5", p)
	}
	if avg := meanRho(s); math.Abs(avg) > 0.05 {
		t.Fatalf("Dither 平均 ρ=%.3f，独立前提不成立", avg)
	}
}

// TestTruncateLinearScaling：误差相关且有方向偏置时，RMS 应贴住 E1·n。
func TestTruncateLinearScaling(t *testing.T) {
	s := Chain(build(), 100, NewQuantizer(12, Truncate, 0))
	e1 := s[0].RMSDeg
	m := s[99].RMSDeg
	sqrt := e1 * 10 // √100
	lin := e1 * 100
	if math.Abs(m-lin) >= math.Abs(m-sqrt) {
		t.Fatalf("n=100: 实测 %.4f 离 n 预测 %.4f 比 √n 预测 %.4f 更远", m, lin, sqrt)
	}
	if p := Exponent(s, 10, 100); p < 0.85 || p > 1.1 {
		t.Fatalf("Truncate log-log 斜率 %.3f，应≈1", p)
	}
	if avg := meanRho(s); avg < 0.2 {
		t.Fatalf("Truncate 平均 ρ=%.3f，误差并未同向", avg)
	}
	if s[99].Bias > -0.1 {
		t.Fatalf("Truncate 偏置/Δ = %.3f，应显著为负", s[99].Bias)
	}
}

// TestNearestSaturates：最近点映射幂等，漂移在第一次后基本不再增长。
func TestNearestSaturates(t *testing.T) {
	s := Chain(build(), 100, NewQuantizer(12, Nearest, 0))
	if s[99].Unchanged < 0.99 {
		t.Fatalf("n=100 逐位不变占比 %.3f，量化不幂等", s[99].Unchanged)
	}
	if s[99].RMSDeg > s[9].RMSDeg*1.01 {
		t.Fatalf("n=100 RMS %.4f 明显大于 n=10 的 %.4f，未饱和", s[99].RMSDeg, s[9].RMSDeg)
	}
	if p := Exponent(s, 10, 100); math.Abs(p) > 0.05 {
		t.Fatalf("Nearest log-log 斜率 %.3f，应≈0", p)
	}
}

func meanRho(s []Sample) float64 {
	var sum float64
	var n int
	for i := 1; i < len(s); i++ {
		if !math.IsNaN(s[i].Rho) {
			sum += s[i].Rho
			n++
		}
	}
	if n == 0 {
		return math.NaN()
	}
	return sum / float64(n)
}
