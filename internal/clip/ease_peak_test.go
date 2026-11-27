package clip

// 缓动导数峰值与角速度上限的核对测试。
//
// 口径：单段关键帧之间，总时长 T 固定，旋转角 Δθ（度），缓动 f:[0,1]->[0,1]。
// 角速度 ω(u) = Δθ/T · f'(u)，峰值角速度 = Δθ/T · M，M = max f'。
// 约束 ω_peak <= ω_max 等价于 M <= K := ω_max·T/Δθ。
//
// 这里只验证与具体场景无关的两条闭式，场景数值见
// analysis/easing_peak_speed.py 与 artifacts/easing_peak_speed.md：
//   1) internal/clip.ease 等价于 cubic-bezier(1/3, 0, 2/3, 1)，M = 3/2；
//   2) 对称族 P1=(a,0) P2=(1-a,1) 的峰值导数 M(a) = 1/(1-a)，
//      临界位置 a* = 1 - 1/K。

import (
	"math"
	"testing"
)

// bezEase 求 cubic-bezier(0,0)-(a,0)-(1-a,1)-(1,1) 在归一化时间 u 处的值，
// 用二分反解 x(s)=u（该族 x 严格单调）。
func bezEase(a, u float64) float64 {
	lo, hi := 0.0, 1.0
	for i := 0; i < 80; i++ {
		s := 0.5 * (lo + hi)
		m := 1 - s
		x := 3*m*m*s*a + 3*m*s*s*(1-a) + s*s*s
		if x < u {
			lo = s
		} else {
			hi = s
		}
	}
	s := 0.5 * (lo + hi)
	m := 1 - s
	return 3*m*s*s + s*s*s
}

// peakDerivative 用中心差分估计 max f'，仅作独立数值核对。
func peakDerivative(a float64, n int) float64 {
	const h = 1e-6
	best := 0.0
	for i := 0; i <= n; i++ {
		u := float64(i) / float64(n)
		lo, hi := u-h, u+h
		if lo < 0 {
			lo = 0
		}
		if hi > 1 {
			hi = 1
		}
		d := (bezEase(a, hi) - bezEase(a, lo)) / (hi - lo)
		if d > best {
			best = d
		}
	}
	return best
}

func TestEaseIsSmoothstepBezier(t *testing.T) {
	for i := 0; i <= 100; i++ {
		u := float64(i) / 100.0
		got := bezEase(1.0/3.0, u)
		want := ease(u)
		if math.Abs(got-want) > 1e-9 {
			t.Fatalf("u=%.2f: bezier(1/3,0,2/3,1)=%.12f, ease()=%.12f", u, got, want)
		}
	}
}

func TestSymmetricPeakClosedForm(t *testing.T) {
	for _, a := range []float64{0.0, 0.10, 0.25, 0.40, 1.0 / 3.0} {
		got := peakDerivative(a, 20000)
		want := 1.0 / (1.0 - a)
		if math.Abs(got-want) > 5e-4 {
			t.Fatalf("a=%.4f: 数值峰值 %.8f, 闭式 %.8f", a, got, want)
		}
	}
}

func TestCriticalPositionMeetsCap(t *testing.T) {
	// 场景：Δθ=90°, T=1s, ω_max=120°/s => K=4/3, a*=1-1/K=1/4。
	const thetaDeg, T, wMax = 90.0, 1.0, 120.0
	K := wMax * T / thetaDeg
	aCrit := 1.0 - 1.0/K
	if math.Abs(aCrit-0.25) > 1e-12 {
		t.Fatalf("a* = %.12f, 期望 1/4", aCrit)
	}
	peak := thetaDeg / T * peakDerivative(aCrit, 20000)
	if math.Abs(peak-wMax) > 0.05 {
		t.Fatalf("临界点峰值 %.6f 应等于上限 %.6f", peak, wMax)
	}
	// 仓库现有 ease 等价 a=1/3，峰值 135°/s，已超 120°/s。
	repoPeak := thetaDeg / T * peakDerivative(1.0/3.0, 20000)
	if repoPeak <= wMax {
		t.Fatalf("现有 ease 峰值 %.6f 应超过上限 %.6f", repoPeak, wMax)
	}
}
