package drift

import (
	"math"
	"sort"

	"goanim/internal/quat"
)

// Sample 是连续压缩到第 n 轮时的观测。
//
//   - RMSDeg / MaxDeg / P50Deg：全段所有帧、所有骨骼相对原始段的姿态夹角（度）
//     的均方根 / 最大值 / 中位数。
//   - Rho：逐分量“上一轮舍入误差”与“本轮舍入误差”的一阶相关系数（Pearson，扣均值）。
//     独立前提要求它≈0。
//   - SignAgree：两轮误差都非零时同号的占比。独立时≈0.5；同向舍入时明显高于 0.5。
//   - Bias：逐分量“本轮误差均值 / 网格步长 Δ”。这是误差的系统性方向，决定律是 √n 还是 n。
//   - StepDeg：网格步长 Δ（度）。
//   - Unchanged：本轮输出与输入逐位相同的分量占比。幂等映射≈1，此时漂移饱和。
type Sample struct {
	N         int
	RMSDeg    float64
	MaxDeg    float64
	P50Deg    float64
	Rho       float64
	SignAgree float64
	Bias      float64
	StepDeg   float64
	Unchanged float64
}

// Chain 从参考段出发连续压缩 n 轮，返回第 1…n 轮的统计。
// 第 i 轮的输入就是第 i-1 轮的输出；全程使用同一个 Quantizer。
func Chain(clip [][]quat.Q, n int, qz *Quantizer) []Sample {
	type item struct{ ref, cur quat.Q }
	items := make([]item, 0, Frames*Bones)
	for f := range clip {
		for b := range clip[f] {
			items = append(items, item{ref: clip[f][b], cur: clip[f][b]})
		}
	}

	var prevErr []quat.Q
	stepDeg := Step(qz.Bits) * 180 / math.Pi
	out := make([]Sample, 0, n)

	for it := 1; it <= n; it++ {
		curErr := make([]quat.Q, len(items))
		unchanged, total := 0, 0
		var sumComp float64
		for i := range items {
			next := qz.Quant(items[i].cur)
			curErr[i] = sub(next, items[i].cur)
			for k := 0; k < 4; k++ {
				total++
				sumComp += comp(curErr[i], k)
				if comp(next, k) == comp(items[i].cur, k) {
					unchanged++
				}
			}
			items[i].cur = next
		}

		s := Sample{
			N:   it,
			Rho: math.NaN(), SignAgree: math.NaN(),
			Bias:      sumComp / float64(total) / Step(qz.Bits),
			StepDeg:   stepDeg,
			Unchanged: float64(unchanged) / float64(total),
		}
		if prevErr != nil {
			s.Rho = pearson(prevErr, curErr)
			s.SignAgree = signAgreement(prevErr, curErr)
		}

		angles := make([]float64, len(items))
		var sq, mx float64
		for i := range items {
			a := AttitudeAngle(items[i].ref, items[i].cur) * 180 / math.Pi
			angles[i] = a
			sq += a * a
			if a > mx {
				mx = a
			}
		}
		sort.Float64s(angles)
		s.RMSDeg = math.Sqrt(sq / float64(len(angles)))
		s.MaxDeg = mx
		s.P50Deg = angles[len(angles)/2]
		out = append(out, s)

		prevErr = curErr
	}
	return out
}

func pearson(a, b []quat.Q) float64 {
	n := len(a) * 4
	av := make([]float64, 0, n)
	bv := make([]float64, 0, n)
	var sa, sb float64
	for i := range a {
		for k := 0; k < 4; k++ {
			x, y := comp(a[i], k), comp(b[i], k)
			av = append(av, x)
			bv = append(bv, y)
			sa += x
			sb += y
		}
	}
	ma, mb := sa/float64(n), sb/float64(n)
	var cov, va, vb float64
	for i := range av {
		da, db := av[i]-ma, bv[i]-mb
		cov += da * db
		va += da * da
		vb += db * db
	}
	if va == 0 || vb == 0 {
		return math.NaN()
	}
	return cov / math.Sqrt(va*vb)
}

func signAgreement(a, b []quat.Q) float64 {
	agree, n := 0, 0
	for i := range a {
		for k := 0; k < 4; k++ {
			x, y := comp(a[i], k), comp(b[i], k)
			if x == 0 || y == 0 {
				continue
			}
			n++
			if (x > 0) == (y > 0) {
				agree++
			}
		}
	}
	if n == 0 {
		return math.NaN()
	}
	return float64(agree) / float64(n)
}

func comp(q quat.Q, k int) float64 {
	switch k {
	case 0:
		return q.W
	case 1:
		return q.X
	case 2:
		return q.Y
	default:
		return q.Z
	}
}

func sub(a, b quat.Q) quat.Q {
	return quat.Q{W: a.W - b.W, X: a.X - b.X, Y: a.Y - b.Y, Z: a.Z - b.Z}
}

// Exponent 用最小二乘拟合 log(RMS)=p·log(n)+c，取区间 [n0,n1]，返回斜率 p。
// p≈0.5 平方根叠加，p≈1 线性叠加，p≈0 饱和。
func Exponent(samples []Sample, n0, n1 int) float64 {
	var sx, sy, sxx, sxy, cnt float64
	for n := n0; n <= n1; n++ {
		x := math.Log(float64(n))
		y := math.Log(samples[n-1].RMSDeg)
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
