// 对抗构造：把量化误差刻意堆到根节点，检验先验界 θ·(Σb)·q 是否被顶到/越过。
// 与主实验同 N=4096、同 8-bit 量化；这里不放随机权重，而是人为选取
// 让根节点局部量化偏差达到 ~q/2 的权重，并令其子姿态夹角取到 θ。
package main

import (
	"fmt"
	"math"

	"goanim/internal/quat"
)

func adversarialRun(L int, arity []int, qStep float64) {
	N := 1
	for _, b := range arity {
		N *= b
	}
	theta := 60.0 * math.Pi / 180.0
	// 根节点 b0 个子节点，构造一个权重使其量化偏差接近 q/2：
	// 取 w1 = 0.5 + q/4，其余均匀分 0.5−w1。量化后 w1' 最近格点偏差约 q/4（单步最大可达 q/2，
	// 重新归一后略小）。
	b0 := arity[0]
	raw := make([]float64, b0)
	raw[0] = 0.5 + qStep/4
	rest := (1 - raw[0]) / float64(b0-1)
	for i := 1; i < b0; i++ {
		raw[i] = rest
	}
	qw, delta := quantize(raw)

	// 构造 b0 个子姿态：子 0 绕 x 轴 +theta/2，其余绕 x 轴 -theta/2，
	// 使任意两子姿态夹角恰为 theta（同平面反向）。
	qs := make([]quat.Q, b0)
	h := theta / 2
	qs[0] = quat.Q{W: math.Cos(h), X: math.Sin(h)}
	for i := 1; i < b0; i++ {
		qs[i] = quat.Q{W: math.Cos(h), X: -math.Sin(h)}
	}
	// 全量参考：用 raw 权重一次性混合；树结果：用 qw 混合（根层即决定偏差，
	// 下层设为无误差均匀混合，不放大也不缩小）。
	ref := seqSlerp(qs, raw)
	got := seqSlerp(qs, qw)
	meas := quat.Angle(ref, got) * 180 / math.Pi

	sumB := 0
	for _, b := range arity {
		sumB += b
	}
	thetaDeg := theta * 180 / math.Pi
	prior := thetaDeg * float64(sumB) * qStep
	mid := thetaDeg * float64(sumB) * delta
	// 根层直接偏差上界 θ·δ（单关节），这是该构造下真正适用的紧界。
	rootBound := thetaDeg * delta

	status := "界内"
	if meas > prior+1e-12 {
		status = "越过先验界!"
	} else if meas > rootBound+1e-9 {
		status = "越过根层紧界（不应发生）"
	}
	fmt.Printf("L=%d N=%d arity=%v\n", L, N, arity)
	fmt.Printf("  根节点局部偏差 δ=%.3e (q=%.3e)，实测夹角 %.4f 度\n", delta, qStep, meas)
	fmt.Printf("  先验界 θ·(Σb)·q = %.4f 度；中间界 θ·(Σb)·δ = %.4f；根层紧界 θ·δ = %.4f → %s\n\n",
		prior, mid, rootBound, status)
}

func mainAdversarial() {	qStep := 1.0 / 256.0
	adversarialRun(2, []int{64, 64}, qStep)
	adversarialRun(4, []int{8, 8, 8, 8}, qStep)
	adversarialRun(8, []int{4, 4, 4, 4, 2, 2, 2, 2}, qStep)
}
