// 惯性混合分析：把每帧输出反馈为下帧输入的一阶迭代，
// 实测三组反馈系数的收敛帧数与稳态误差（姿态夹角，单位度）。
//
// 模型：y_n = Slerp(y_{n-1}, target_n, 1-λ)，λ 为反馈系数。
// 实验一（无噪声目标）：测收敛帧数，对照理论 n = ln(ε/e0)/ln(λ)。
// 实验二（目标含每帧抖动 σ）：测稳态误差 RMS，对照理论 σ·√((1-λ)/(1+λ))。
package main

import (
	"fmt"
	"math"
	"math/rand"

	"goanim/internal/quat"
)

const (
	e0Deg    = 30.0 // 初始姿态偏差（度）
	epsDeg   = 0.5  // 收敛容差（度）
	sigmaDeg = 1.0  // 目标每帧抖动标准差（度）
	frames   = 400  // 仿真帧数
	warmup   = 200  // 稳态统计起始帧
	budget   = 60   // 收敛帧数预算（1s @ 60fps）
)

// mul 四元数乘法（a∘b）。
func mul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}

// axisAngle 由轴角构造单位四元数，deg 单位为度。
func axisAngle(deg float64, ax [3]float64) quat.Q {
	n := math.Sqrt(ax[0]*ax[0] + ax[1]*ax[1] + ax[2]*ax[2])
	h := deg * math.Pi / 360 // 半角（弧度）
	s := math.Sin(h) / n
	return quat.Q{W: math.Cos(h), X: ax[0] * s, Y: ax[1] * s, Z: ax[2] * s}.Normalize()
}

func degBetween(a, b quat.Q) float64 { return quat.Angle(a, b) * 180 / math.Pi }

// convergeFrames 无噪声目标下，误差首次小于 eps 的帧号。
func convergeFrames(lambda float64) int {
	target := axisAngle(e0Deg, [3]float64{0, 1, 0})
	y := quat.Identity()
	for n := 1; n <= frames; n++ {
		y = quat.Slerp(y, target, 1-lambda)
		if degBetween(y, target) < epsDeg {
			return n
		}
	}
	return -1 // 未收敛
}

// steadyRMS 目标含每帧高斯抖动时，warmup 之后的稳态误差 RMS（度）。
func steadyRMS(lambda float64, seed int64) float64 {
	rng := rand.New(rand.NewSource(seed))
	base := axisAngle(e0Deg, [3]float64{0, 1, 0})
	y := base // 从目标出发，直接考察稳态
	sum, cnt := 0.0, 0
	for n := 1; n <= frames; n++ {
		ax := [3]float64{rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64()}
		jitter := axisAngle(sigmaDeg*rng.NormFloat64(), ax)
		target := mul(base, jitter).Normalize()
		y = quat.Slerp(y, target, 1-lambda)
		if n > warmup {
			e := degBetween(y, base)
			sum += e * e
			cnt++
		}
	}
	return math.Sqrt(sum / float64(cnt))
}

func main() {
	fmt.Printf("初始偏差 e0=%.1f°  容差 ε=%.2f°  抖动 σ=%.2f°  预算=%d 帧\n\n", e0Deg, epsDeg, sigmaDeg, budget)
	fmt.Printf("%6s | %8s %8s | %8s %8s | %s\n", "λ", "n理论", "n实测", "ess理论", "ess实测", "结论")
	for _, lambda := range []float64{0.8, 0.9, 0.95} {
		nTheory := math.Ceil(math.Log(epsDeg/e0Deg) / math.Log(lambda))
		essTheory := sigmaDeg * math.Sqrt((1-lambda)/(1+lambda))
		nMeas := convergeFrames(lambda)
		essMeas := steadyRMS(lambda, 42)
		verdict := "OK"
		if nMeas < 0 || nMeas > budget {
			verdict = "超预算"
		}
		fmt.Printf("%6.2f | %8.0f %8d | %8.3f %8.3f | %s\n",
			lambda, nTheory, nMeas, essTheory, essMeas, verdict)
	}
}
