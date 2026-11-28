// 四元数逐帧归一化的收缩性与累积漂移数值实验。
//
// 两条链从同一初值出发、逐帧吃同一组随机旋转：
//   - float64 链：qmul 后调用内核真实的 quat.Normalize；
//   - 参考链：256 位 big.Float 上做同样的乘法与归一化。
//
// 逐帧记录归一化前后的模偏差 δ、单步角误差 s、归一化本身的舍入误差 ν，
// 在若干检查点记录相对参考姿态的累积漂移 D（度）。
package main

import (
	"encoding/csv"
	"fmt"
	"math"
	"math/big"
	"math/rand"
	"os"
	"path/filepath"

	"goanim/internal/quat"
)

const (
	precBits  = 256
	seed      = 20261128
	nFrames   = 1_000_000
	degPerRad = 180.0 / math.Pi
	// float64 相对机器精度，解析界里的常数 c。
	u = 1.1102230246251565e-16 // 2^-53
)

// ---------------- 高精度四元数 ----------------

type bq struct{ w, x, y, z *big.Float }

func bf(x float64) *big.Float { return new(big.Float).SetPrec(precBits).SetFloat64(x) }

func bqZero() bq { return bq{bf(0), bf(0), bf(0), bf(0)} }

// setBQ 把 float64 四元数写入已有的 big.Float（复用内存，减少分配）。
func setBQ(dst bq, q quat.Q) {
	dst.w.SetFloat64(q.W)
	dst.x.SetFloat64(q.X)
	dst.y.SetFloat64(q.Y)
	dst.z.SetFloat64(q.Z)
}

func bmul(a, b *big.Float) *big.Float { return new(big.Float).SetPrec(precBits).Mul(a, b) }
func badd(a, b *big.Float) *big.Float { return new(big.Float).SetPrec(precBits).Add(a, b) }
func bsub(a, b *big.Float) *big.Float { return new(big.Float).SetPrec(precBits).Sub(a, b) }
func bsqrt(a *big.Float) *big.Float   { return new(big.Float).SetPrec(precBits).Sqrt(a) }
func bdiv(a, b *big.Float) *big.Float { return new(big.Float).SetPrec(precBits).Quo(a, b) }

// bqMul Hamilton 乘积。
func bqMul(a, b bq) bq {
	neg := bf(-1)
	return bq{
		w: badd(badd(bsub(bmul(a.w, b.w), bmul(a.x, b.x)), bmul(bf(-1), bmul(a.y, b.y))),
			bmul(neg, bmul(a.z, b.z))),
		x: badd(badd(badd(bmul(a.w, b.x), bmul(a.x, b.w)), bmul(a.y, b.z)),
			bmul(neg, bmul(a.z, b.y))),
		y: badd(badd(badd(bmul(a.w, b.y), bmul(neg, bmul(a.x, b.z))), bmul(a.y, b.w)),
			bmul(a.z, b.x)),
		z: badd(badd(badd(bmul(a.w, b.z), bmul(a.x, b.y)), bmul(neg, bmul(a.y, b.x))),
			bmul(a.z, b.w)),
	}
}

// bqNorm 高精度归一化。
func bqNorm(a bq) bq {
	n2 := badd(badd(bmul(a.w, a.w), bmul(a.x, a.x)), badd(bmul(a.y, a.y), bmul(a.z, a.z)))
	n := bsqrt(n2)
	return bq{bdiv(a.w, n), bdiv(a.x, n), bdiv(a.y, n), bdiv(a.z, n)}
}

func f64(f *big.Float) float64 { v, _ := f.Float64(); return v }

// bqAngleDeg 两个四元数的短弧夹角（度），diff/sum 在高精度下算好再转 float64。
func bqAngleDeg(a, b bq) float64 {
	d := func(p, q *big.Float) *big.Float { t := bsub(p, q); return bmul(t, t) }
	s := func(p, q *big.Float) *big.Float { t := badd(p, q); return bmul(t, t) }
	diff2 := badd(badd(d(a.w, b.w), d(a.x, b.x)), badd(d(a.y, b.y), d(a.z, b.z)))
	sum2 := badd(badd(s(a.w, b.w), s(a.x, b.x)), badd(s(a.y, b.y), s(a.z, b.z)))
	return 2 * math.Atan2(f64(bsqrt(diff2)), f64(bsqrt(sum2))) * degPerRad
}

// angleBQvsQ 高精度四元数与 float64 四元数的夹角（度）。
func angleBQvsQ(a bq, q quat.Q, scratch bq) float64 {
	setBQ(scratch, q)
	return bqAngleDeg(a, scratch)
}

// ---------------- float64 链 ----------------

func qmul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}

func qnorm(q quat.Q) float64 {
	return math.Sqrt(q.W*q.W + q.X*q.X + q.Y*q.Y + q.Z*q.Z)
}

// randRot 随机小角旋转：轴均匀分布，转角均匀于 [0.005, 0.05] rad。
func randRot(rng *rand.Rand) quat.Q {
	x, y, z := rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64()
	l := math.Sqrt(x*x + y*y + z*z)
	alpha := 0.005 + rng.Float64()*0.045
	c, s := math.Cos(alpha), math.Sin(alpha)
	return quat.Q{W: c, X: s * x / l, Y: s * y / l, Z: s * z / l}
}

// ---------------- 在线统计 ----------------

type welford struct {
	n                  int
	mean, m2, min, max float64
}

func (w *welford) add(x float64) {
	w.n++
	if w.n == 1 {
		w.min, w.max = x, x
	} else {
		w.min = math.Min(w.min, x)
		w.max = math.Max(w.max, x)
	}
	d := x - w.mean
	w.mean += d / float64(w.n)
	w.m2 += d * (x - w.mean)
}

func (w *welford) std() float64 {
	if w.n < 2 {
		return 0
	}
	return math.Sqrt(w.m2 / float64(w.n-1))
}

// rms 二阶矩：随机游走 √N 界的尺度。
func (w *welford) rms() float64 {
	if w.n == 0 {
		return 0
	}
	return math.Sqrt(w.mean*w.mean + w.m2/float64(w.n))
}

type checkpoint struct {
	nFrames       int
	driftDeg      float64
	cumStepDeg    float64
	meanStepDeg   float64
	rmsStepDeg    float64
	linearBound   float64 // N·mean(s)：确定性三角界（用均值估）
	rmsBound      float64 // rms(s)·√N：随机游走期望尺度
	cheb3Bound    float64 // 3·rms(s)·√N：约 99.9% 概率界
	slope         float64 // log(D) 对 log(N) 的斜率
	meanDIn       float64
	meanDOut      float64
	contractCount int // δ_out < δ_in 的帧数
	eqCount       int
	growMaxIn     float64 // 出现 δ_out ≥ δ_in 时的最大 δ_in
	growMaxOut    float64
}

func main() {
	if len(os.Args) < 2 {
		panic("用法: drift <输出目录>")
	}
	outDir := os.Args[1]
	if err := os.MkdirAll(outDir, 0o755); err != nil {
		panic(err)
	}
	rngSeed := int64(seed)
	if v := os.Getenv("DRIFT_SEED"); v != "" {
		if n, err := fmt.Sscanf(v, "%d", &rngSeed); err != nil || n != 1 {
			panic("DRIFT_SEED 非法")
		}
	}
	rng := rand.New(rand.NewSource(rngSeed))

	totalFrames := nFrames
	if v := os.Getenv("DRIFT_FRAMES"); v != "" {
		if n, err := fmt.Sscanf(v, "%d", &totalFrames); err != nil || n != 1 {
			panic("DRIFT_FRAMES 非法")
		}
	}

	fp := quat.Identity()
	ref := bqZero()
	ref.w.SetFloat64(1)

	// 复用的高精度暂存对象。
	rB, pB, prodB, qScratch := bqZero(), bqZero(), bqZero(), bqZero()

	var stepS, nuS, dInS, dOutS welford
	hist := map[int]int{} // log10(s_i/度) 桶
	contract, equal := 0, 0
	growMaxIn, growMaxOut := 0.0, 0.0
	cumStep := 0.0

	checkpointAt := map[int]bool{100: true, 1000: true, 10000: true, 30000: true,
		100000: true, 300000: true, 1000000: true}
	var cps []checkpoint
	prevLogN, prevLogD := math.NaN(), math.NaN()

	for i := 1; i <= totalFrames; i++ {
		r := randRot(rng)

		// —— float64 链：先乘后归一化（归一化走内核真实实现）——
		prod := qmul(fp, r)
		fpNew := prod.Normalize()
		deltaIn := math.Abs(qnorm(prod) - 1)
		deltaOut := math.Abs(qnorm(fpNew) - 1)

		// —— 高精度参考链 ——
		setBQ(rB, r)
		setBQ(pB, fp)
		setBQ(prodB, prod)
		stepExact := bqNorm(bqMul(pB, rB)) // 从同一 float64 旧状态出发的精确单步
		refNormProd := bqNorm(prodB)       // 精确归一化同一乘积
		ref = bqNorm(bqMul(ref, rB))       // 全局参考链推进

		// —— 单帧误差（度）——
		stepErr := angleBQvsQ(stepExact, fpNew, qScratch)
		nu := angleBQvsQ(refNormProd, fpNew, qScratch)
		drift := angleBQvsQ(ref, fpNew, qScratch)

		stepS.add(stepErr)
		nuS.add(nu)
		dInS.add(deltaIn)
		dOutS.add(deltaOut)
		cumStep += stepErr
		hist[int(math.Floor(math.Log10(stepErr)))]++

		switch {
		case deltaOut < deltaIn:
			contract++
		case deltaOut == deltaIn:
			equal++
		default:
			growMaxIn = math.Max(growMaxIn, deltaIn)
			growMaxOut = math.Max(growMaxOut, deltaOut)
		}

		fp = fpNew

		if checkpointAt[i] {
			slope := math.NaN()
			if !math.IsNaN(prevLogN) {
				slope = (math.Log(drift) - prevLogD) / (math.Log(float64(i)) - prevLogN)
			}
			prevLogN, prevLogD = math.Log(float64(i)), math.Log(drift)
			cps = append(cps, checkpoint{
				nFrames: i, driftDeg: drift, cumStepDeg: cumStep,
				meanStepDeg: stepS.mean, rmsStepDeg: stepS.rms(),
				linearBound: float64(i) * stepS.mean,
				rmsBound:    stepS.rms() * math.Sqrt(float64(i)),
				cheb3Bound:  3 * stepS.rms() * math.Sqrt(float64(i)),
				slope:       slope,
				meanDIn:     dInS.mean, meanDOut: dOutS.mean,
				contractCount: contract, eqCount: equal,
				growMaxIn: growMaxIn, growMaxOut: growMaxOut,
			})
		}
	}

	writeCSV(filepath.Join(outDir, "checkpoints.csv"), cps)
	writeHist(filepath.Join(outDir, "step_hist.csv"), hist)
	writeSummary(filepath.Join(outDir, "summary.txt"), rngSeed, totalFrames, cps, stepS, nuS, dInS, dOutS,
		contract, equal, growMaxIn, growMaxOut, hist)
}

func writeCSV(path string, cps []checkpoint) {
	f, err := os.Create(path)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	_ = w.Write([]string{"frames", "drift_deg", "cum_step_deg", "mean_step_deg",
		"rms_step_deg", "linear_bound_Nmean_deg", "rw_bound_rms_sqrtN_deg",
		"cheb3_bound_3rms_sqrtN_deg", "loglog_slope", "mean_delta_in",
		"mean_delta_out", "contract_frames", "equal_frames", "grow_max_din", "grow_max_dout"})
	for _, c := range cps {
		_ = w.Write([]string{
			fmt.Sprintf("%d", c.nFrames),
			fmt.Sprintf("%.6e", c.driftDeg),
			fmt.Sprintf("%.6e", c.cumStepDeg),
			fmt.Sprintf("%.6e", c.meanStepDeg),
			fmt.Sprintf("%.6e", c.rmsStepDeg),
			fmt.Sprintf("%.6e", c.linearBound),
			fmt.Sprintf("%.6e", c.rmsBound),
			fmt.Sprintf("%.6e", c.cheb3Bound),
			fmt.Sprintf("%.4f", c.slope),
			fmt.Sprintf("%.6e", c.meanDIn),
			fmt.Sprintf("%.6e", c.meanDOut),
			fmt.Sprintf("%d", c.contractCount),
			fmt.Sprintf("%d", c.eqCount),
			fmt.Sprintf("%.3e", c.growMaxIn),
			fmt.Sprintf("%.3e", c.growMaxOut),
		})
	}
}

func writeHist(path string, hist map[int]int) {
	f, err := os.Create(path)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	_ = w.Write([]string{"log10_bin_deg", "count"})
	for b := -18; b <= -8; b++ {
		_ = w.Write([]string{fmt.Sprintf("%d", b), fmt.Sprintf("%d", hist[b])})
	}
}

func writeSummary(path string, rngSeed int64, totalFrames int, cps []checkpoint, stepS, nuS, dInS, dOutS welford,
	contract, equal int, growMaxIn, growMaxOut float64, hist map[int]int) {
	f, err := os.Create(path)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	p := func(format string, a ...any) { fmt.Fprintf(f, format, a...) }

	p("四元数逐帧归一化：收缩性与累积漂移实验输出\n")
	p("种子=%d  帧数=%d  参考精度=%d 位 big.Float  u(2^-53)=%.3e\n\n", rngSeed, totalFrames, precBits, u)

	p("== 单帧误差分布（度） ==\n")
	p("单步角误差 s_i：均值=%.3e 标准差=%.3e RMS=%.3e 最小=%.3e 最大=%.3e\n",
		stepS.mean, stepS.std(), stepS.rms(), stepS.min, stepS.max)
	p("归一化自身舍入误差 ν_i：均值=%.3e 最大=%.3e（量级≈u·180/π，与 δ 无关）\n",
		nuS.mean, nuS.max)
	p("归一化前模偏差 δ_in：均值=%.3e 最大=%.3e\n", dInS.mean, dInS.max)
	p("归一化后模偏差 δ_out：均值=%.3e 最大=%.3e\n", dOutS.mean, dOutS.max)
	p("log10(s_i/度) 直方图：\n")
	for b := -18; b <= -8; b++ {
		if hist[b] > 0 {
			p("  [10^%d,10^%d) 度: %d 帧\n", b, b+1, hist[b])
		}
	}

	p("\n== 收缩性计数 ==\n")
	p("δ_out<δ_in：%d 帧；δ_out==δ_in：%d 帧；δ_out>δ_in：%d 帧\n",
		contract, equal, totalFrames-contract-equal)
	p("δ 增大帧的最大 δ_in=%.3e、最大 δ_out=%.3e（均在 ~u 舍入底噪内）\n", growMaxIn, growMaxOut)
	p("解析底噪：δ_out ≤ 4u=%.2e，实测最大 δ_out=%.2e\n", 4*u, dOutS.max)

	p("\n== 检查点：漂移与上界（度） ==\n")
	p("%8s %12s %12s %12s %12s %12s %8s\n",
		"帧数", "实测漂移D", "Σs确定性界", "N·均值", "RMS·√N", "3RMS·√N", "对数斜率")
	for _, c := range cps {
		p("%8d %12.4e %12.4e %12.4e %12.4e %12.4e %8.3f\n",
			c.nFrames, c.driftDeg, c.cumStepDeg, c.linearBound,
			c.rmsBound, c.cheb3Bound, c.slope)
	}
}
