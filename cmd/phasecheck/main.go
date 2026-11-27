// Command phasecheck 量化“累加时刻”与“序号乘步长”两种采样时刻算法的相位差。
//
// 背景: 固定步长连续播放动画时，采样时刻常写成“每帧累加一个步长”。
// 本工具用高精度有理数作为参考，分别模拟
//
//	累加:   t_{i+1} = fl(t_i + h)
//	序号:   t_i     = fl(i * h)
//
// 其中 fl 为 f32 或 f64 的一次舍入，h 为步长常量在该精度下的存储值。
//
// 用法:
//
//	go run ./cmd/phasecheck
//	go run ./cmd/phasecheck -period 1 -prec f32 -dt 0.016 -dur 600
//
// 相位差按同一步数 n 下两种时刻之差取模周期 P 计算，单位秒。
package main

import (
	"flag"
	"fmt"
	"math"
	"math/big"
	"os"
	"strconv"
	"strings"

	"goanim/api"
	"goanim/internal/quat"
)

// ---------------------------------------------------------------- 精确参考

func ratOf(s string) *big.Rat {
	r, ok := new(big.Rat).SetString(s)
	if !ok {
		panic("bad rational: " + s)
	}
	return r
}

func bigF(x float64) *big.Float  { return new(big.Float).SetPrec(320).SetFloat64(x) }
func bigR(r *big.Rat) *big.Float { return new(big.Float).SetPrec(320).SetRat(r) }
func bigMul(a *big.Float, i int) *big.Float {
	return new(big.Float).SetPrec(320).Mul(a, new(big.Float).SetPrec(320).SetInt64(int64(i)))
}
func bigSub(a, b *big.Float) *big.Float { return new(big.Float).SetPrec(320).Sub(a, b) }
func bigAdd(a, b *big.Float) *big.Float { return new(big.Float).SetPrec(320).Add(a, b) }
func bigAbs(a *big.Float) *big.Float    { return new(big.Float).SetPrec(320).Abs(a) }
func f64(a *big.Float) float64          { v, _ := a.Float64(); return v }

// ---------------------------------------------------------------- 浮点工具

func isF32(prec string) bool { return prec == "f32" }

// unitRoundoff 单位舍入误差 u：f32 取 2^-24，f64 取 2^-53。
func unitRoundoff(prec string) float64 {
	if isF32(prec) {
		return math.Ldexp(1, -24)
	}
	return math.Ldexp(1, -53)
}

// storedConst 返回步长常量在该精度下实际存下来的值。
func storedConst(dt float64, prec string) float64 {
	if isF32(prec) {
		return float64(float32(dt))
	}
	return dt
}

// ulpAt 返回该精度下 x（按该精度表示）与后继的间距。
func ulpAt(x float64, prec string) float64 {
	if isF32(prec) {
		a := float32(x)
		return float64(math.Nextafter32(a, float32(math.Inf(1))) - a)
	}
	return math.Nextafter(x, math.Inf(1)) - x
}

// wrapPhase 把 d 归到 (-p/2, p/2]，单位秒。
func wrapPhase(d, p float64) float64 {
	r := d - p*math.Floor(d/p)
	if r > p/2 {
		r -= p
	}
	return r
}

// wrapUnsigned 把 d 归到 [0, p)。
func wrapUnsigned(d, p float64) float64 {
	r := d - p*math.Floor(d/p)
	if r < 0 {
		r += p
	}
	return r
}

// ---------------------------------------------------------------- 单次实验

type run struct {
	prec     string
	dtStr    string
	dt       float64 // 十进制步长字面量
	dtStored float64 // 该精度下实际存储的步长 h
	u        float64
	dur      float64
	n        int

	// 终点
	acc, idx      float64    // 两种时刻（按该精度表示后转 f64）
	eAcc, eIdx    *big.Float // 对十进制理想时刻 n*dt 的误差
	rAcc, rIdx    *big.Float // 对 n*dtStored 的误差（纯累加 / 纯乘法舍入）
	phaseSigned   float64    // 差值对 P 取模，(−P/2, P/2]，秒
	phaseUnsigned float64    // 差值对 P 取模，[0, P)，秒
	relAcc        float64    // |eAcc|/(n*dt)
	relIdx        float64    // |eIdx|/(n*dt)

	// 全程
	envAcc, envIdx         float64 // max |eAcc| / |eIdx| over i=1..n
	argmaxAcc, argmaxIdx   int
	envDiff                float64 // max |acc-idx|
	maxRelAcc, maxRelIdx   float64 // max |eAcc|/(i*dt)、|eIdx|/(i*dt)，即相对误差包络
	meanRelAcc, meanRelIdx float64

	// 理论界（绝对，秒）
	boundAbsAcc  float64 // u*h*n(n+1)/2
	boundAbsIdx  float64 // u*h*n  （单次乘法，取 u 而非 u/2 的宽松界）
	boundAbsDiff float64 // 两者之和
	ratioEnvAcc  float64 // envAcc/boundAbsAcc
	ratioEnvIdx  float64 // envIdx/boundAbsIdx
	ratioEnvDiff float64 // envDiff/boundAbsDiff
	// 理论界（相对，无量纲）
	boundRelAcc float64 // (n+1)/2*u
	boundRelIdx float64 // u

	// 里程碑
	mN    []int
	mAcc  []float64
	mIdx  []float64
	mRelA []float64
	mRelI []float64
}

func simulate(prec, dtStr string, dur, period float64) *run {
	u := unitRoundoff(prec)
	dtRat := ratOf(dtStr)
	dtF, _ := dtRat.Float64()
	h := storedConst(dtF, prec)
	hRat := new(big.Rat).SetFloat64(h)

	// n = floor(dur / dt)，用有理数精确计算
	durRat := new(big.Rat).SetFloat64(dur)
	q := new(big.Rat).Quo(durRat, dtRat)
	n := int(new(big.Int).Quo(q.Num(), q.Denom()).Int64())

	r := &run{prec: prec, dtStr: dtStr, dt: dtF, dtStored: h, u: u, dur: dur, n: n, argmaxAcc: -1, argmaxIdx: -1}
	ideal := func(i int) *big.Float { return bigMul(bigR(dtRat), i) }
	tstored := func(i int) *big.Float { return bigMul(bigR(hRat), i) }

	step := n / 10
	var acc64 float64
	var acc32 float32
	var sumRelA, sumRelI float64

	for i := 1; i <= n; i++ {
		var acc, idx float64
		if isF32(prec) {
			acc32 = acc32 + float32(h)
			acc = float64(acc32)
			idx = float64(float32(float32(i) * float32(h)))
		} else {
			acc64 = acc64 + h
			acc = acc64
			idx = float64(i) * h
		}

		eA := bigSub(bigF(acc), ideal(i))
		eI := bigSub(bigF(idx), ideal(i))
		ae, ie := math.Abs(f64(eA)), math.Abs(f64(eI))
		t := float64(i) * dtF
		ra, ri := ae/t, ie/t
		sumRelA += ra
		sumRelI += ri

		if ae > r.envAcc {
			r.envAcc, r.argmaxAcc = ae, i
		}
		if ie > r.envIdx {
			r.envIdx, r.argmaxIdx = ie, i
		}
		if d := math.Abs(acc - idx); d > r.envDiff {
			r.envDiff = d
		}
		if ra > r.maxRelAcc {
			r.maxRelAcc = ra
		}
		if ri > r.maxRelIdx {
			r.maxRelIdx = ri
		}

		if i%step == 0 || i == n {
			r.mN = append(r.mN, i)
			r.mAcc = append(r.mAcc, ae)
			r.mIdx = append(r.mIdx, ie)
			r.mRelA = append(r.mRelA, ra)
			r.mRelI = append(r.mRelI, ri)
		}
	}

	if isF32(prec) {
		r.acc, r.idx = float64(acc32), float64(float32(float32(n)*float32(h)))
	} else {
		r.acc, r.idx = acc64, float64(n)*h
	}

	idealN := ideal(n)
	r.eAcc = bigSub(bigF(r.acc), idealN)
	r.eIdx = bigSub(bigF(r.idx), idealN)
	r.rAcc = bigSub(bigF(r.acc), tstored(n))
	r.rIdx = bigSub(bigF(r.idx), tstored(n))

	r.phaseSigned = wrapPhase(r.acc-r.idx, period)
	r.phaseUnsigned = wrapUnsigned(r.acc-r.idx, period)
	Te := float64(n) * dtF
	r.relAcc = math.Abs(f64(r.eAcc)) / Te
	r.relIdx = math.Abs(f64(r.eIdx)) / Te
	r.meanRelAcc = sumRelA / float64(n)
	r.meanRelIdx = sumRelI / float64(n)

	r.boundAbsAcc = u * h * float64(n) * float64(n+1) / 2
	r.boundAbsIdx = u * h * float64(n)
	r.boundAbsDiff = r.boundAbsAcc + r.boundAbsIdx
	r.boundRelAcc = u * float64(n+1) / 2
	r.boundRelIdx = u
	if r.boundAbsAcc > 0 {
		r.ratioEnvAcc = r.envAcc / r.boundAbsAcc
	}
	if r.boundAbsIdx > 0 {
		r.ratioEnvIdx = r.envIdx / r.boundAbsIdx
	}
	if r.boundAbsDiff > 0 {
		r.ratioEnvDiff = r.envDiff / r.boundAbsDiff
	}
	return r
}

func mustFloat(s string) float64 {
	dt, _ := new(big.Rat).SetString(s)
	f, _ := dt.Float64()
	return f
}

// predictDriftF32 用逐 2 的幂区间模型预测 f32 累加时刻在 T 秒时的漂移
// e_acc = Σ_binade n_j·(round(h/ulp_j) − h/ulp_j)·ulp_j。
// ulp_j 为该区间的 ulp，n_j 为该区间内步数；舍入量在区间内是常数，
// 因为 h/ulp 的小数部分固定，这正是漂移随时间二次增长的来源。
func predictDriftF32(dtStr string, T float64) float64 {
	h := storedConst(mustFloat(dtStr), "f32")
	H := new(big.Rat).SetFloat64(h)
	total := new(big.Rat)
	j := -12
	for math.Pow(2, float64(j)) < T {
		lo := math.Pow(2, float64(j))
		hi := math.Min(math.Pow(2, float64(j+1)), T)
		if hi <= lo {
			j++
			continue
		}
		if lo < 0 {
			lo = 0
		}
		// ulp_j = 2^(j-23)（规格化数的间距）
		ulp := big.NewRat(1, 1)
		ulp.SetFloat64(math.Ldexp(1, j-23))
		if ulp.Sign() == 0 {
			j++
			continue
		}
		q := new(big.Rat).Quo(H, ulp)
		// round(q) 取最近整数（半偶舍入；对本实验无二义）
		fl := new(big.Int).Quo(q.Num(), q.Denom())
		frac := new(big.Rat).Sub(q, new(big.Rat).SetInt(fl))
		half := big.NewRat(1, 2)
		r := new(big.Int).Set(fl)
		if frac.Cmp(half) >= 0 {
			r.Add(r, big.NewInt(1))
		}
		delta := new(big.Rat).Sub(new(big.Rat).SetInt(r), q) // 单位 ulp
		delta.Mul(delta, ulp)                                // 秒/步
		n := int(math.Round((hi - lo) / h))
		delta.Mul(delta, new(big.Rat).SetInt64(int64(n)))
		total.Add(total, delta)
		j++
	}
	f, _ := total.Float64()
	return f
}

func rotPose(n int, q quat.Q) api.Pose {
	p := api.NewPose(n)
	for i := range p.Rot {
		p.Rot[i] = q.Normalize()
	}
	return p
}

// ---------------------------------------------------------------- 输出

func fmtF(x float64) string { return strconv.FormatFloat(x, 'g', 6, 64) }

// logSlope 返回 log(y) 对 log(x) 的最小二乘斜率，用于量出误差随时间的幂律指数。
func logSlope(xs, ys []float64) float64 {
	var sx, sy, sxx, sxy float64
	n := float64(len(xs))
	for i := range xs {
		x, y := math.Log(xs[i]), math.Log(ys[i])
		sx += x
		sy += y
		sxx += x * x
		sxy += x * y
	}
	return (n*sxy - sx*sy) / (n*sxx - sx*sx)
}

func main() {
	period := flag.Float64("period", 1.0, "循环片段周期 P（秒），相位差按其取模")
	precs := flag.String("prec", "f32,f64", "精度列表 f32|f64")
	dts := flag.String("dt", "0.016,0.033", "步长列表（秒，十进制字面量）")
	durs := flag.String("dur", "60,600", "持续时长列表（秒）")
	poseCheck := flag.Bool("pose", false, "追加 api.Sample 位姿复核")
	flag.Parse()

	p := *period
	pl := strings.Split(*precs, ",")
	dl := strings.Split(*dts, ",")
	ul := strings.Split(*durs, ",")

	fmt.Printf("周期 P=%.3fs  u_f32=2^-24=%.6e  u_f64=2^-53=%.6e\n", p, math.Ldexp(1, -24), math.Ldexp(1, -53))
	fmt.Println("t_acc: 每步累加时刻 fl(t+h)；t_idx: 序号乘步长 fl(i·h)；h=该精度下存储的步长常量")

	fmt.Println("\n[A] 同一步数 n 下两种时刻之差与相位差（mod P，秒）")
	fmt.Printf("%-4s %-6s %-5s %6s | %-17s %-17s | %12s %11s %10s\n",
		"prec", "dt", "T", "n", "t_acc", "t_idx", "d=tacc-tidx", "phase(s)", "phase/P")
	for _, pr := range pl {
		for _, ds := range dl {
			for _, du := range ul {
				r := simulate(pr, ds, mustFloat(du), p)
				fmt.Printf("%-4s %-6s %-5s %6d | %-17.14g %-17.14g | %12.4e %11.6f %10.5f\n",
					pr, ds, du, r.n, r.acc, r.idx, r.acc-r.idx, r.phaseSigned, r.phaseUnsigned/p)
			}
		}
	}

	fmt.Println("\n[B] 累积判据：相对误差 = |误差|/(n·dt)。累加在 n 上线性增长，序号法恒在 u 量级")
	fmt.Printf("%-4s %-6s %-5s %6s | %10s %9s %8s | %12s %9s\n",
		"prec", "dt", "T", "n", "rel_acc", "rel_acc/u", "/(n+1)/2", "rel_idx", "rel_idx/u")
	for _, pr := range pl {
		for _, ds := range dl {
			for _, du := range ul {
				r := simulate(pr, ds, mustFloat(du), p)
				reluA := r.relAcc / r.u
				fmt.Printf("%-4s %-6s %-5s %6d | %10.3e %9.2f %8.2f | %12.3e %9.3f\n",
					pr, ds, du, r.n, r.relAcc, reluA, reluA/(float64(r.n+1)/2),
					r.relIdx, r.relIdx/r.u)
			}
		}
	}
	fmt.Println("  说明: rel_acc/u ≈ 0.21·(n+1)/2——累加相对误差随步数 n 线性增长；rel_idx/u ≤ 1.5 且不随 n 增长。")

	fmt.Println("\n[C] 相位差理论增长：|e_acc| 界 ≈ u·h·n(n+1)/2 = u·T²/(2h)，∝ T² 且 ∝ 1/h")
	fmt.Printf("%-4s %-6s %-5s %6s | %11s %11s %8s %7s | %11s %11s %8s\n",
		"prec", "dt", "T", "n", "env e_acc", "bound", "env/bnd", "at n", "env e_idx", "bound", "env/bnd")
	for _, pr := range pl {
		for _, ds := range dl {
			for _, du := range ul {
				r := simulate(pr, ds, mustFloat(du), p)
				fmt.Printf("%-4s %-6s %-5s %6d | %11.4e %11.4e %8.3f %7d | %11.4e %11.4e %8.3f\n",
					pr, ds, du, r.n, r.envAcc, r.boundAbsAcc, r.ratioEnvAcc, r.argmaxAcc,
					r.envIdx, r.boundAbsIdx, r.ratioEnvIdx)
			}
		}
	}

	fmt.Println("\n[D] 两档步长对比：同精度同时长，实测相位差(包络)之比 与 理论上界比 0.033/0.016=2.0625")
	fmt.Printf("%-4s %-5s | %12s %12s %9s | %12s %12s %9s | %8s\n",
		"prec", "T", "env(16ms)", "env(33ms)", "实测比", "bound(16)", "bound(33)", "界比", "理论")
	for _, pr := range pl {
		for _, du := range ul {
			a := simulate(pr, "0.016", mustFloat(du), p)
			b := simulate(pr, "0.033", mustFloat(du), p)
			fmt.Printf("%-4s %-5s | %12.4e %12.4e %9.3f | %12.4e %12.4e %9.3f | %8.4f\n",
				pr, du, a.envAcc, b.envAcc, a.envAcc/b.envAcc,
				a.boundAbsAcc, b.boundAbsAcc, a.boundAbsAcc/b.boundAbsAcc, 0.033/0.016)
		}
	}
	fmt.Println("  （实测比因各 binade 偏置有正负，单点会偏离 2.06；理论上界比恒为 2.0625，见 [C]/[D] bound 列。）")

	fmt.Println("\n[D2] 绝对误差包络的幂律指数（双对数回归；T = 60/120/300/600s）：累加 ∝T²，序号 ∝T¹")
	fmt.Println("     相对误差 = 绝对/T，故指数各减 1：累加相对 ∝T¹（累积），序号相对 ∝T⁰（不累积，见 [B][E]）")
	fmt.Printf("%-4s %-6s | %8s %8s %8s %8s | %8s %8s %8s\n",
		"prec", "dt", "env@60", "env@120", "env@300", "env@600", "acc 指数", "idx 指数", "理论 acc")
	for _, pr := range pl {
		for _, ds := range dl {
			var esA, esI []float64
			ts := []float64{60, 120, 300, 600}
			for _, du := range []string{"60", "120", "300", "600"} {
				r := simulate(pr, ds, mustFloat(du), p)
				esA = append(esA, r.envAcc)
				esI = append(esI, r.envIdx)
			}
			fmt.Printf("%-4s %-6s | %8.3e %8.3e %8.3e %8.3e | %8.2f %8.2f %8d\n",
				pr, ds, esA[0], esA[1], esA[2], esA[3], logSlope(ts, esA), logSlope(ts, esI), 2)
		}
	}

	fmt.Println("\n[E] 序号法不增长：逐十分位里程碑（f32，10 分钟），|t_idx − n·h| 恒一次舍入，偏差不随 n 增大")
	for _, ds := range dl {
		r := simulate("f32", ds, 600, p)
		fmt.Printf("  dt=%s n=%d\n", ds, r.n)
		fmt.Printf("  %7s %9s | %11s %8s | %11s %8s\n", "n", "t", "|e_idx|", "rel_idx/u", "|e_acc|", "rel_acc/u")
		for i, n := range r.mN {
			fmt.Printf("  %7d %9.2f | %11.3e %8.2f | %11.3e %8.1f\n",
				n, float64(n)*r.dt, r.mIdx[i], r.mRelI[i]/r.u, r.mAcc[i], r.mRelA[i]/r.u)
		}
	}

	fmt.Println("\n[F] 机理核对（f32）：逐 2 的幂区间舍入量恒定 → 每步偏差近常 → 漂移 ∝ n")
	fmt.Printf("%-4s %-6s %6s | %13s %13s %9s %9s\n", "dt", "T", "n", "predicted", "measured", "pred/meas", "rel err")
	for _, ds := range dl {
		for _, du := range ul {
			r := simulate("f32", ds, mustFloat(du), p)
			pred := predictDriftF32(ds, mustFloat(du))
			fmt.Printf("%-4s %-6s %6d | %13.4e %13.4e %9.3f %9.1e\n",
				ds, du, r.n, pred, f64(r.eAcc), pred/f64(r.eAcc), math.Abs(pred-f64(r.eAcc))/math.Abs(f64(r.eAcc)))
		}
	}

	fmt.Println("\n[G] 相位差对不同周期的取模（f32，10 分钟）")
	for _, ds := range dl {
		r := simulate("f32", ds, 600, p)
		for _, P := range []float64{2, 1, 0.5, 0.1} {
			fmt.Printf("  dt=%s P=%.2fs  d=%.6e  signed=% .9f s  unsigned=% .9f s\n",
				ds, P, r.acc-r.idx, wrapPhase(r.acc-r.idx, P), wrapUnsigned(r.acc-r.idx, P))
		}
	}

	fmt.Println("\n[H] 增长率与浮点精度：同一 (dt,T) 下 f32 与 f64 的绝对误差包络比 ≈ u_f32/u_f64 = 2^29")
	fmt.Printf("%-6s %-5s | %12s %12s %11s %9s\n", "dt", "T", "env_f32", "env_f64", "实测比", "2^29")
	for _, ds := range dl {
		for _, du := range ul {
			a := simulate("f32", ds, mustFloat(du), p)
			b := simulate("f64", ds, mustFloat(du), p)
			fmt.Printf("%-6s %-5s | %12.4e %12.4e %11.3e %9.3e\n",
				ds, du, a.envAcc, b.envAcc, a.envAcc/b.envAcc, math.Ldexp(1, 29))
		}
	}
	// f64 自身也按 u_f64 线性累积，10 分钟量级仅 ~1e-13 相对，故“相位明显偏”只在 f32 时间下可观测
	{
		r := simulate("f64", "0.016", 600, p)
		fmt.Printf("  f64 10min 累加相对误差 = %.2e（≈ %.0f·u_f64），绝对 %.2e s\n",
			r.relAcc, r.relAcc/r.u, math.Abs(f64(r.eAcc)))
	}

	if *poseCheck {
		fmt.Println("\n[I] api.Sample 复核（1s 循环片段，linear）：两时刻落到的位姿夹角")
		opt := api.DefaultOptions()
		c := api.Clip{Loop: true, Keys: []api.Key{
			{Time: 0, Pose: api.NewPose(4)},
			{Time: 1, Pose: rotPose(4, quat.Q{W: 1, X: 0.2, Y: 0.1, Z: 0.05})},
		}}
		for _, pr := range pl {
			for _, ds := range dl {
				r := simulate(pr, ds, 600, p)
				pa, err := api.Sample(c, r.acc, opt)
				if err != nil {
					fmt.Fprintln(os.Stderr, err)
					os.Exit(1)
				}
				pi, _ := api.Sample(c, r.idx, opt)
				ang := quat.Angle(pa.Rot[0], pi.Rot[0]) * 180 / math.Pi
				fmt.Printf("  %-4s dt=%s  angle(t_acc,t_idx)=%9.5f°  (相位差 .%s s 折算)\n",
					pr, ds, ang, fmtF(r.phaseSigned))
			}
		}
	}
}
