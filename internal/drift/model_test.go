package drift

import (
	"math"
	"testing"
)

// 这组测试直接检验“累计误差和”的律，与具体编解码解耦：
//
//   - 零均值误差（无论是否相关）→ 渐近 √n；
//     相关会让小 n 段的表观指数升高、常数变大，但斜率最终回到 0.5。
//   - 非零均值误差（无论是否相关）→ n。
//
// 因此“相邻舍入方向相关 ⇒ 线性增长”这个因果链并不成立；
// 线性来自每轮误差的非零均值（系统偏置），相关只影响常数与过渡段。
func TestErrorSumScalingLaws(t *testing.T) {
	const nMax = 10000
	cases := []struct {
		name   string
		mu     float64
		rho    float64
		n0, n1 int
		want   float64
		tol    float64
	}{
		{"indep-zero-mean", 0, 0, 100, 1000, 0.5, 0.05},
		{"corr-zero-mean-asymptotic", 0, 0.8, 1000, 10000, 0.5, 0.05},
		{"corr-zero-mean-transient-higher", 0, 0.8, 10, 100, 0.62, 0.07},
		{"indep-biased", 2, 0, 100, 1000, 1.0, 0.05},
		{"corr-biased", 2, 0.8, 100, 1000, 1.0, 0.05},
	}
	for _, c := range cases {
		rms := ModelRMS(ModelSpec{
			Mu: c.mu, Sigma: 1, Rho: c.rho, Tracks: 2048, NMax: nMax, Seed: 12345,
		})
		got := ExponentOf(rms, c.n0, c.n1)
		if math.Abs(got-c.want) > c.tol {
			t.Fatalf("%s: log-log 斜率[%d,%d] = %.3f，期望 %.2f±%.2f",
				c.name, c.n0, c.n1, got, c.want, c.tol)
		}
		t.Logf("%-28s 斜率[%d,%d]=%.3f", c.name, c.n0, c.n1, got)
	}
}

// TestCorrelationOnlyTransient：同一 σ 下，ρ=0.8 的零均值序列在 n=100 处的
// RMS 远低于线性外推的 10 倍基准，说明相关本身没有把 √n 变成 n。
func TestCorrelationOnlyTransient(t *testing.T) {
	base := ModelRMS(ModelSpec{Sigma: 1, Tracks: 2048, NMax: 100, Seed: 7})
	corr := ModelRMS(ModelSpec{Sigma: 1, Rho: 0.8, Tracks: 2048, NMax: 100, Seed: 7})
	linBase := base[0] * 100 // 线性外推
	if corr[99] > 0.5*linBase {
		t.Fatalf("ρ=0.8 零均值 n=100 RMS=%.1f 已接近线性外推 %.1f，相关本身不应致线性",
			corr[99], linBase)
	}
}
