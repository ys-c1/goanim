// 相位错位实验：证明不重采样、按帧索引直接混合不同帧率片段时，
// 混合发生在彼此错位的相位上，并量化等效时长偏差。
//
// 做法：构造一段“相位时钟”动作——位姿 Pos[0][0] 恒等于片段本地时间 τ，
// 关键帧按各自原生帧率排布，线性插值下任意时刻采样都精确返回 τ。
// 这样混合结果的 Pos[0][0] 就是混合时实际取到的内容相位，可直接读数。
package main

import (
	"fmt"
	"math"

	"goanim/api"
)

const (
	fFast    = 60 // 公共快帧率（主输出网格），Hz
	steps    = 60 // 输出帧数：60 帧 × 1/60s = 1.0s 墙钟观测窗
	clipSpan = 3  // 关键帧覆盖秒数，保证观测窗内不碰边界
)

// buildClockClip 构造原生帧率为 fps 的时钟片段：第 k 帧位于时刻 k/fps，
// 其 Pos[0][0] 也等于 k/fps，线性插值后 Sample(t) 的读数恒为 t。
func buildClockClip(fps int) api.Clip {
	n := fps*clipSpan + 1
	keys := make([]api.Key, n)
	for k := 0; k < n; k++ {
		tau := float64(k) / float64(fps)
		pose := api.NewPose(1)
		pose.Pos[0][0] = tau
		keys[k] = api.Key{Time: tau, Pose: pose}
	}
	return api.Clip{Keys: keys, Loop: false}
}

// frac 取非负小数部分，抹掉浮点尾差。
func frac(x float64) float64 {
	r := math.Mod(x, 1.0)
	if r < 0 {
		r += 1
	}
	if math.Abs(r-math.Round(r)) < 1e-9 {
		return math.Round(r)
	}
	return r
}

func runCombo(label string, fSlow int) {
	dfast := 1.0 / fFast
	dslow := 1.0 / float64(fSlow)
	r := float64(fFast) / float64(fSlow) // 帧率比（快/慢）
	m := math.Floor(r)
	p := r - m // 帧率比的小数部分，单独报出

	slow := buildClockClip(fSlow)
	fast := buildClockClip(fFast)
	opt := api.DefaultOptions() // linear，权重容差 1e-6
	weights := []float64{0.5, 0.5}

	fmt.Printf("================ 组合 %s：%dfps 配 %dfps ================\n", label, fSlow, fFast)
	fmt.Printf("帧长 Δ慢=%.6fs  Δ快=%.6fs\n", dslow, dfast)
	fmt.Printf("帧率比 r = %d/%d = %.6f，整数部分 m=%d，小数部分 frac(r)=%.6f\n", fFast, fSlow, r, int(m), p)

	// 理论错位量：每输出一步的亚帧滑移 = frac(r) × 快帧帧长
	delta := p * dfast
	tol := 0.5 * dfast // 容差：半帧（快帧）
	fmt.Printf("理论每步错位量 δ = frac(r)×Δ快 = %.6f × %.6f = %.9fs（%.3f 个快帧）\n", p, dfast, delta, p)
	fmt.Printf("容差（半帧）= %.9fs；判定：", tol)
	if delta < tol {
		fmt.Println("δ < 半帧 → 落在区间内")
	} else {
		fmt.Println("δ ≥ 半帧 → 落在区间外（端点为严格小于，等于即在外）")
	}

	// 逐帧实测：亚帧残差序列（快帧单位）与两条混合路径的内容相位
	var maxRes float64
	var firstRes []float64
	phiNaive := make([]float64, steps+1)
	phiCorrect := make([]float64, steps+1)
	maxCtrlErr := 0.0

	for n := 0; n <= steps; n++ {
		// 慢片段采样点换算成快帧索引后，与快片段索引 n 之间的亚帧残差
		res := frac(float64(n) * r)
		if n < 8 {
			firstRes = append(firstRes, res)
		}
		if res > maxRes {
			maxRes = res
		}

		// 路径 A（不重采样）：两条片段都按各自本地帧索引 n 推进
		ps, _ := api.Sample(slow, float64(n)*dslow, opt)
		pf, _ := api.Sample(fast, float64(n)*dfast, opt)
		mixed, err := api.Blend([]api.Pose{ps, pf}, weights, opt)
		if err != nil {
			panic(err)
		}
		phiNaive[n] = mixed.Pos[0][0]

		// 路径 B（对照组）：统一按墙钟时刻 n/60 重采样后再混合
		wall := float64(n) * dfast
		cs, _ := api.Sample(slow, wall, opt)
		cf, _ := api.Sample(fast, wall, opt)
		cmixed, err := api.Blend([]api.Pose{cs, cf}, weights, opt)
		if err != nil {
			panic(err)
		}
		phiCorrect[n] = cmixed.Pos[0][0]
		if e := math.Abs(phiCorrect[n] - wall); e > maxCtrlErr {
			maxCtrlErr = e
		}
	}

	fmt.Printf("实测亚帧残差 frac(n·r) 前 8 帧 = %v\n", firstRes)
	fmt.Printf("实测最大亚帧残差 = %.3f 个快帧 = %.9fs（理论每步滑移 %.3f 帧）\n",
		maxRes, maxRes*dfast, p)

	// 等效时长：用混合相位反推有效播放速率与“播完 1s 内容所需墙钟”
	v := phiNaive[steps] / (float64(steps) * dfast) // 1s 墙钟内消耗的内容秒数
	teq := 1.0 / v                                  // 等效时长（秒）
	dev := teq - 1.0                                // 等效时长偏差（秒，负=提前播完=偏快）
	fmt.Printf("不重采样混合：1.000s 墙钟内内容相位走到 %.6fs，有效速率 v=%.6f 倍速\n",
		phiNaive[steps], v)
	fmt.Printf("等效时长 T_eq=1/v=%.6fs，等效时长偏差 ΔT=%.6fs\n", teq, dev)
	fmt.Printf("对照组（统一墙钟重采样）最大偏差 = %.2es，证明内核本身无失真\n\n", maxCtrlErr)
}

func main() {
	runCombo("区间内", 30) // 60/30 = 2/1，frac=0
	runCombo("区间外", 24) // 60/24 = 5/2，frac=0.5
}
