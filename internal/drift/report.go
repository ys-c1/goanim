package drift

import "math"

// Report 汇总一次完整扫描。
type Report struct {
	Bits    int
	StepDeg float64
	NMax    int
	Series  []Series
}

// Series 是一种舍入模式随压缩次数 n 的曲线。
type Series struct {
	Mode      Mode
	Samples   []Sample
	Exponent  float64 // [10,100] 区间 log-log 斜率
	RhoMean   float64 // n>=2 的平均一阶相关系数
	AgreeMean float64 // n>=2 的平均同号占比
	BiasMean  float64 // n>=2 的平均（误差均值/Δ）
}

// Point 是单一压缩次数下按本系列自身 E1 锚定的两种预测。
type Point struct {
	N        int
	Measured float64
	MaxDeg   float64
	P50Deg   float64
	SqrtPred float64
	LinPred  float64
	Rho      float64
	Bias     float64
	Closer   string // "sqrt" 或 "linear"
}

// AllModes 是参与对照的顺序。
var AllModes = []Mode{Dither, Truncate, Nearest}

// BuildReport 跑完整实验。抖动种子固定，便于逐位复现。
func BuildReport(bits, nMax int) Report {
	clip := BuildClip()
	rep := Report{Bits: bits, StepDeg: Step(bits) * 180 / math.Pi, NMax: nMax}
	for _, m := range AllModes {
		s := Chain(clip, nMax, NewQuantizer(bits, m, 0xC0FFEE))
		ser := Series{
			Mode:     m,
			Samples:  s,
			Exponent: Exponent(s, 10, min(100, nMax)),
		}
		var rho, agree, bias, nr float64
		for i := 1; i < len(s); i++ {
			if !math.IsNaN(s[i].Rho) {
				rho += s[i].Rho
				nr++
			}
			if !math.IsNaN(s[i].SignAgree) {
				agree += s[i].SignAgree
			}
			bias += math.Abs(s[i].Bias)
		}
		if nr > 0 {
			ser.RhoMean = rho / nr
			ser.AgreeMean = agree / nr
			ser.BiasMean = bias / nr
		}
		rep.Series = append(rep.Series, ser)
	}
	return rep
}

// SeriesOf 按模式取出曲线。
func (r Report) SeriesOf(m Mode) *Series {
	for i := range r.Series {
		if r.Series[i].Mode == m {
			return &r.Series[i]
		}
	}
	return nil
}

// PointAt 用本系列第 1 轮的 RMS 作为 E1，给出第 n 轮的实测与两种预测。
func (s Series) PointAt(n int) (Point, bool) {
	if n < 1 || n > len(s.Samples) {
		return Point{}, false
	}
	e1 := s.Samples[0].RMSDeg
	smp := s.Samples[n-1]
	sq := e1 * math.Sqrt(float64(n))
	lin := e1 * float64(n)
	closer := "sqrt"
	if math.Abs(smp.RMSDeg-lin) < math.Abs(smp.RMSDeg-sq) {
		closer = "linear"
	}
	return Point{
		N: n, Measured: smp.RMSDeg, MaxDeg: smp.MaxDeg, P50Deg: smp.P50Deg,
		SqrtPred: sq, LinPred: lin, Rho: smp.Rho, Bias: smp.Bias, Closer: closer,
	}, true
}

// RelDev 是实测相对某条预测的偏差比例。
func RelDev(measured, pred float64) float64 {
	if pred == 0 {
		return math.NaN()
	}
	return (measured - pred) / pred
}

func min(a, b int) int {
	if a < b {
		return a
	}
	return b
}
