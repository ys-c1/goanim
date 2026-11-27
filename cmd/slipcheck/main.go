// slipcheck 验证双人交互动画的接触滑移上界：逐帧对齐下，接触时段内
// 峰值滑移量 S 满足 S <= V·Δt（V 为残余相对速度最大值，Δt 为帧长）。
//
// 场景：A 手匀速拖动（x 方向）并在接触中段做一次快速拍击（y 方向高斯
// 凸起）；B 手未对齐时从远处接近、停留、离开。接触时段按两掌心距离
// < 1 格判定。对齐方式：接触时段内每个帧点上把 B 吸附到 A，帧间线性
// 插值。对三组帧长（1/30、1/60、1/120 s）测量峰值滑移，并分别与
// "真实最大相对速度"和"帧采样速度"给出的上界比较。
package main

import (
	"fmt"
	"math"
)

const (
	eps   = 1.0   // 接触阈值（格）
	u     = 3.0   // A 手水平拖动速度（格/秒）
	amp   = 0.5   // 拍击幅度（格）
	sig   = 0.008 // 拍击高斯宽度（秒）
	tStar = 1.05  // 拍击中心时刻（秒）
	tEnd  = 1.6   // 仿真总长（秒）
	dtF   = 2e-5  // 精细采样步长（秒）
)

// yA 是 A 手 y 方向位移（一次快速拍击）。
func yA(t float64) float64 {
	d := (t - tStar) / sig
	return amp * math.Exp(-d*d)
}

// yAdot 是 yA 的导数。
func yAdot(t float64) float64 {
	d := (t - tStar) / sig
	return -2 * (t - tStar) / (sig * sig) * amp * math.Exp(-d*d)
}

// gap 是未对齐时两掌心距离的 x 分量：接近 -> 停留 -> 离开。
func gap(t float64) float64 {
	switch {
	case t < 1.0:
		return 2.5 - 2*t
	case t < 1.1:
		return 0.5
	default:
		return 0.5 + 2*(t-1.1)
	}
}

// inContact 按未对齐掌心距离 < 1 格判定接触。
func inContact(t float64) bool {
	return math.Hypot(gap(t), yA(t)) < eps
}

func main() {
	// 接触时段 I = [t0, t1]
	t0, t1 := math.NaN(), math.NaN()
	for t := 0.0; t <= tEnd; t += dtF {
		if inContact(t) {
			if math.IsNaN(t0) {
				t0 = t
			}
			t1 = t
		}
	}
	fmt.Printf("接触时段 I = [%.4f, %.4f] s，时长 %.4f s（阈值 %.0f 格）\n",
		t0, t1, t1-t0, eps)
	fmt.Printf("拍击：幅度 %.2f 格，宽度 sigma=%.3f s（有效持续 ~%.3f s），中心 t=%.2f s\n\n",
		amp, sig, 4*sig, tStar)

	fmt.Println("帧长Δt(s) | 滑移S(格) | 累计L(格) | V真(格/s) | 上界V真·Δt | V采样(格/s) | 上界V采·Δt | S≤V真·Δt | S≤V采·Δt")
	fmt.Println("----------+-----------+-----------+-----------+-----------+-------------+-----------+----------+----------")
	for _, fps := range []float64{30, 60, 120} {
		dt := 1 / fps
		// 接触时段内的对齐帧 [kf, kl]：帧点处 d=0，帧间线性插值。
		kf := int(math.Ceil(t0/dt - 1e-9))
		kl := int(math.Floor(t1/dt + 1e-9))

		S, L, vTrue, vSamp := 0.0, 0.0, 0.0, 0.0
		for k := kf; k < kl; k++ {
			ta, tb := float64(k)*dt, float64(k+1)*dt
			// x 方向匀速，割线速度恒为 u，残余为零；只需看 y。
			secY := (yA(tb) - yA(ta)) / dt
			if r := math.Abs(yAdot(ta) - secY); r > vSamp {
				vSamp = r
			}
			prev := 0.0
			for t := ta; t < tb; t += dtF {
				d := yA(t) - (yA(ta) + secY*(t-ta))
				if math.Abs(d) > S {
					S = math.Abs(d)
				}
				v := math.Abs(yAdot(t) - secY)
				if v > vTrue {
					vTrue = v
				}
				L += math.Abs(d-prev) // 累计滑移：d 的全变差
				prev = d
			}
		}
		ok := func(b bool) string {
			if b {
				return "成立"
			}
			return "超出!"
		}
		fmt.Printf("%.5f   | %.4f    | %.4f    | %.2f      | %.4f    | %.2f        | %.4f    | %s     | %s\n",
			dt, S, L, vTrue, vTrue*dt, vSamp, vSamp*dt,
			ok(S <= vTrue*dt+1e-12), ok(S <= vSamp*dt+1e-12))
	}
}
