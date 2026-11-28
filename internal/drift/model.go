package drift

import "math"

// 误差序列模型：只研究“逐次舍入误差 δ_i 的和”服从什么律，与具体编解码无关。
//
// 这一层存在的理由：把“相关”与“偏置”分开。真实的截断量化两者都有，
// 只看实测无法判断是哪一项把 √n 推成了 n。用可控的误差序列可以直接量出来：
//
//	μ=0, ρ=0   独立零均值        → RMS ∝ √n
//	μ=0, ρ>0   相关但零均值      → RMS 仍 ∝ √n，常数变大
//	μ≠0, ρ=0   独立但有偏置      → RMS ∝ n
//	μ≠0, ρ>0   相关且有偏置      → RMS ∝ n
//
// 连续压缩满足恒等式 q_n - q_0 = Σ_{i=1}^n δ_i（量化在每步只做加法），
// 所以下面这些和式规律就是漂移规律。

// ModelSpec 描述误差序列的统计量（每个四元数分量独立同分布）。
type ModelSpec struct {
	Mu     float64 // 单步误差均值
	Sigma  float64 // 单步误差标准差
	Rho    float64 // 滞后一阶自相关系数（0 为独立）
	Tracks int     // 标量轨道数，应为 4 的倍数（4 个分量组成一个四元数）
	NMax   int
	Seed   uint64
}

// ModelRMS 返回第 1…NMax 轮时，累计误差折算成姿态夹角（度）的 RMS。
// 小角度下姿态角 θ≈2‖e‖，e 为四元数向量误差。
func ModelRMS(spec ModelSpec) []float64 {
	rng := newSplitMix(spec.Seed)
	tracks := spec.Tracks
	if tracks < 4 {
		tracks = 4
	}
	tracks -= tracks % 4

	prev := make([]float64, tracks) // AR(1) 的历史（零均值部分）
	sum := make([]float64, tracks)  // 累计误差
	out := make([]float64, spec.NMax)

	for it := 1; it <= spec.NMax; it++ {
		for t := 0; t < tracks; t++ {
			w := spec.Sigma * rng.Norm()
			if spec.Rho != 0 {
				// 严格 AR(1)：x_i = ρ·x_{i-1} + w_i，w_i ~ N(0,σ²)。
				// 平稳后 x 每步都带 1/√(1-ρ²) 的方差放大，这才是“相关抬高常数”的来源。
				prev[t] = spec.Rho*prev[t] + w
				sum[t] += spec.Mu + prev[t]
			} else {
				sum[t] += spec.Mu + w
			}
		}
		// 每 4 个标量是一个四元数的误差向量
		var acc float64
		nq := tracks / 4
		for q := 0; q < nq; q++ {
			i := q * 4
			e := math.Sqrt(sum[i]*sum[i] + sum[i+1]*sum[i+1] + sum[i+2]*sum[i+2] + sum[i+3]*sum[i+3])
			theta := 2 * e // 小角度
			acc += theta * theta
		}
		out[it-1] = math.Sqrt(acc/float64(nq)) * 180 / math.Pi
	}
	return out
}

// ExponentOf 对任意 RMS 序列拟合 [n0,n1] 区间的 log-log 斜率。
func ExponentOf(rms []float64, n0, n1 int) float64 {
	var sx, sy, sxx, sxy, cnt float64
	for n := n0; n <= n1; n++ {
		x := math.Log(float64(n))
		y := math.Log(rms[n-1])
		sx += x
		sy += y
		sxx += x * x
		sxy += x * y
		cnt++
	}
	den := cnt*sxx - sx*sx
	if den == 0 {
		return math.NaN()
	}
	return (cnt*sxy - sx*sy) / den
}
