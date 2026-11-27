// keybound 验证 docs/keyframe-density.md 的结论：
// 打印下界、时间均匀采样在三条速度曲线下的帧数比对，
// 并用 quat.Angle 数值验证按弧长放帧的构造达到下界。
package main

import (
	"fmt"
	"math"

	"goanim/internal/quat"
)

// 总转角 Θ = 120°（旋转角），允许单步转角两组：2° 与 8°。
const thetaDeg = 120.0

var alphasDeg = []float64{2, 8}

// ceil 的浮点余量：Θ/α 数学上是整数时，浮点误差不应多算一帧。
const eps = 1e-9

// rotAngle 是相邻关键帧的旋转角。quat.Angle 返回 S³ 测地距离
// （四元数作为 4D 向量的夹角），是旋转角的一半，故乘 2。
func rotAngle(a, b quat.Q) float64 {
	return 2 * quat.Angle(a, b)
}

// curve 是速度曲线，peak 为 max s'(u)（均值 mean s' 恒为 1）。
type curve struct {
	name string
	peak float64
}

var curves = []curve{
	{"匀速 s(u)=u", 1},
	{"正弦 (1-cos πu)/2", math.Pi / 2},
	{"阶跃 1/4 时间 3 倍速", 3},
}

// axisAngle 构造绕固定 z 轴转 angle 弧度的单位四元数。
func axisAngle(angle float64) quat.Q {
	h := angle / 2
	return quat.Q{W: math.Cos(h), Z: math.Sin(h)}
}

// lowerBound 是下界 N* = ⌈Θ/α⌉ + 1。
func lowerBound(theta, alpha float64) int {
	return int(math.Ceil(theta/alpha-eps)) + 1
}

// uniformTime 是时间均匀采样所需帧数 ⌈max s'·Θ/α⌉ + 1。
func uniformTime(theta, alpha, peak float64) int {
	return int(math.Ceil(theta*peak/alpha-eps)) + 1
}

// arcPlaced 按弧长均匀放 M = ⌈Θ/α⌉ 步，量每步旋转角，
// 返回帧数、最大单步转角、各步之和（用于三角不等式校验）。
func arcPlaced(theta, alpha float64) (n int, maxStep, total float64) {
	m := int(math.Ceil(theta/alpha - eps))
	prev := axisAngle(0)
	for k := 1; k <= m; k++ {
		q := axisAngle(theta * float64(k) / float64(m))
		d := rotAngle(prev, q)
		if d > maxStep {
			maxStep = d
		}
		total += d
		prev = q
	}
	return m + 1, maxStep, total
}

func main() {
	theta := thetaDeg * math.Pi / 180
	deg := 180 / math.Pi
	for _, ad := range alphasDeg {
		alpha := ad * math.Pi / 180
		lb := lowerBound(theta, alpha)
		fmt.Printf("α = %.0f°，下界 N* = ⌈Θ/α⌉+1 = %d\n", ad, lb)
		for _, c := range curves {
			n := uniformTime(theta, alpha, c.peak)
			r := float64(n) / float64(lb)
			flag := ""
			if r > 2 {
				flag = "  <-- 超过 2：峰值/均值角速度比 = " + fmt.Sprintf("%.3g", c.peak)
			}
			fmt.Printf("  时间均匀  %-22s N = %3d  比值 %.3f%s\n", c.name, n, r, flag)
		}
		n, maxStep, total := arcPlaced(theta, alpha)
		fmt.Printf("  弧长放置  任意曲线              N = %3d  比值 %.3f  最大单步 %.4f° ≤ α\n",
			n, float64(n)/float64(lb), maxStep*deg)
		end := rotAngle(axisAngle(0), axisAngle(theta))
		fmt.Printf("  校验      Angle(q0,qN) = %.4f° ≤ Σ单步 = %.4f°（三角不等式，下界来源）\n",
			end*deg, total*deg)
	}
}
