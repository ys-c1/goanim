// Command interpdist 验证姿态曲线距离（各采样点夹角的最大值）的两条性质：
//
//  1. 三角不等式 d(A,C) <= d(A,B) + d(B,C)，等号当且仅当某采样点处三点共线；
//  2. 线性插值（nlerp）曲线与球面插值（slerp）曲线的距离有只依赖两端夹角 θ
//     的上界 Δ(θ)，与采样帧数 N 无关。
//
// 距离一律用 quat.Angle（短弧旋转角）以度输出。
package main

import (
	"fmt"
	"math"
	"math/rand"

	"goanim/internal/quat"
)

const deg = 180 / math.Pi

// nlerp 线性插值后归一化，自动选短弧。
func nlerp(a, b quat.Q, t float64) quat.Q {
	if a.Dot(b) < 0 {
		b = b.Neg()
	}
	return quat.Q{
		W: a.W + (b.W-a.W)*t,
		X: a.X + (b.X-a.X)*t,
		Y: a.Y + (b.Y-a.Y)*t,
		Z: a.Z + (b.Z-a.Z)*t,
	}.Normalize()
}

// psi 返回 nlerp 方向相对端点 a 的夹角（与 quat.Angle 同单位，弧度）。
// h 为两端夹角之半（S³ 上的弧角）。
func psi(h, t float64) float64 {
	return 2 * math.Atan2(t*math.Sin(h), (1-t)+t*math.Cos(h))
}

// bound 返回 Δ(θ)：max_t |tθ − ψ(t)| 的闭式解（弧度）。
// 驻点满足 t(1−t) = (1 − sin h / h) / (2(1 − cos h))，h = θ/2。
func bound(theta float64) float64 {
	h := theta / 2
	u := (1 - math.Sin(h)/h) / (2 * (1 - math.Cos(h)))
	ts := (1 - math.Sqrt(1-4*u)) / 2
	return math.Abs(ts*2*h - psi(h, ts))
}

// dist 两条曲线在 N 个均匀采样点上的距离（度）。
func dist(curveA, curveB func(t float64) quat.Q, n int) float64 {
	d := 0.0
	for i := 0; i < n; i++ {
		t := float64(i) / float64(n-1)
		if v := quat.Angle(curveA(t), curveB(t)) * deg; v > d {
			d = v
		}
	}
	return d
}

func randQuat(r *rand.Rand) quat.Q {
	return quat.Q{
		W: r.NormFloat64(), X: r.NormFloat64(),
		Y: r.NormFloat64(), Z: r.NormFloat64(),
	}.Normalize()
}

func main() {
	angles := []float64{30, 90, 150}
	frames := []int{4, 16, 64}

	// 绕一般轴旋转 θ 的端点 b（a 取单位四元数）。
	axis := [3]float64{1, 2, 3}
	inv := 1 / math.Sqrt(14)

	fmt.Println("== nlerp 与 slerp 的距离 d(N,θ) 与上界 Δ(θ) ==")
	for _, ad := range angles {
		theta := ad / deg
		s := math.Sin(theta/2) * inv
		a := quat.Identity()
		b := quat.Q{W: math.Cos(theta / 2), X: s * axis[0], Y: s * axis[1], Z: s * axis[2]}
		B := bound(theta) * deg
		fmt.Printf("θ=%3.0f°   上界 Δ(θ)=%.6f°\n", ad, B)
		prev := math.NaN()
		for _, n := range frames {
			d := dist(
				func(t float64) quat.Q { return nlerp(a, b, t) },
				func(t float64) quat.Q { return quat.Slerp(a, b, t) },
				n,
			)
			mono := "  "
			if !math.IsNaN(prev) {
				if d >= prev-1e-12 {
					mono = "不减"
				} else {
					mono = "下降"
				}
			}
			inside := "OK"
			if d > B+1e-9 {
				inside = "越界!"
			}
			fmt.Printf("  N=%2d  d=%.6f°  不超过上界:%s  相对上一帧数:%s\n", n, d, inside, mono)
			prev = d
		}
	}

	fmt.Println("== 上界闭式解 vs 10^6 点稠密采样 ==")
	for _, ad := range angles {
		theta := ad / deg
		h := theta / 2
		m := 0.0
		for i := 0; i <= 1_000_000; i++ {
			t := float64(i) / 1e6
			if v := math.Abs(t*2*h - psi(h, t)); v > m {
				m = v
			}
		}
		fmt.Printf("θ=%3.0f°  闭式 %.6f°  稠密采样 %.6f°\n", ad, bound(theta)*deg, m*deg)
	}

	fmt.Println("== 三角不等式随机验证（20000 组，N=16）==")
	r := rand.New(rand.NewSource(1))
	worst := math.Inf(-1)
	for k := 0; k < 20000; k++ {
		ca := make([]quat.Q, 16)
		cb := make([]quat.Q, 16)
		cc := make([]quat.Q, 16)
		for i := range ca {
			ca[i], cb[i], cc[i] = randQuat(r), randQuat(r), randQuat(r)
		}
		dab := dist(func(t float64) quat.Q { return ca[int(t*15.9999)] }, func(t float64) quat.Q { return cb[int(t*15.9999)] }, 16)
		dbc := dist(func(t float64) quat.Q { return cb[int(t*15.9999)] }, func(t float64) quat.Q { return cc[int(t*15.9999)] }, 16)
		dac := dist(func(t float64) quat.Q { return ca[int(t*15.9999)] }, func(t float64) quat.Q { return cc[int(t*15.9999)] }, 16)
		if v := dac - (dab + dbc); v > worst {
			worst = v
		}
	}
	fmt.Printf("d(A,C)-d(A,B)-d(B,C) 的最大值 = %.3e°（<=0 即成立）\n", worst)

	fmt.Println("== 等号情形：三点共线（同轴单调转角）==")
	// 三条曲线同绕 axis，转角 alpha<=beta<=gamma 且最大值同在下标 15。
	rot := func(angle float64) quat.Q {
		s := math.Sin(angle/2) * inv
		return quat.Q{W: math.Cos(angle / 2), X: s * axis[0], Y: s * axis[1], Z: s * axis[2]}
	}
	mk := func(base, amp float64) func(t float64) quat.Q {
		return func(t float64) quat.Q { return rot((base + amp*t) / deg) }
	}
	dab := dist(mk(0, 40), mk(10, 70), 16)
	dbc := dist(mk(10, 70), mk(25, 110), 16)
	dac := dist(mk(0, 40), mk(25, 110), 16)
	fmt.Printf("d(A,B)=%.6f°  d(B,C)=%.6f°  d(A,C)=%.6f°  和=%.6f°\n", dab, dbc, dac, dab+dbc)
}
