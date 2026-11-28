// Command fkerr 测量骨骼链末端点在两种求值顺序下的位置差：
// 连乘（先把整链合成一个矩阵再作用）与逐个应用（每节依次作用于点）。
// 结果用于验证 docs/fk-roundoff.md 中的等价性与舍入误差界。
package main

import (
	"flag"
	"fmt"
	"math"
	"math/rand"
	"os"
	"path/filepath"
	"strconv"
	"strings"
)

// m4 是 4x4 齐次变换，行主序；m4f 是其 float32 版本。
type m4 [4][4]float64
type m4f [4][4]float32

func ident() m4 {
	var m m4
	for i := 0; i < 4; i++ {
		m[i][i] = 1
	}
	return m
}

func identf() m4f {
	var m m4f
	for i := 0; i < 4; i++ {
		m[i][i] = 1
	}
	return m
}

func mul(a, b m4) (c m4) {
	for i := 0; i < 4; i++ {
		for j := 0; j < 4; j++ {
			s := 0.0
			for k := 0; k < 4; k++ {
				s += a[i][k] * b[k][j]
			}
			c[i][j] = s
		}
	}
	return c
}

// mulf 用 float32 累加，模拟单精度渲染管线的逐次舍入。
func mulf(a, b m4f) (c m4f) {
	for i := 0; i < 4; i++ {
		for j := 0; j < 4; j++ {
			var s float32
			for k := 0; k < 4; k++ {
				s += a[i][k] * b[k][j]
			}
			c[i][j] = s
		}
	}
	return c
}

func apply(m m4, v [4]float64) (r [4]float64) {
	for i := 0; i < 4; i++ {
		s := 0.0
		for k := 0; k < 4; k++ {
			s += m[i][k] * v[k]
		}
		r[i] = s
	}
	return r
}

func applyf(m m4f, v [4]float32) (r [4]float32) {
	for i := 0; i < 4; i++ {
		var s float32
		for k := 0; k < 4; k++ {
			s += m[i][k] * v[k]
		}
		r[i] = s
	}
	return r
}

// dist 是前三维（位置）的欧氏距离，齐次 w 分量不参与。
func dist(a, b [4]float64) float64 {
	d := 0.0
	for i := 0; i < 3; i++ {
		x := a[i] - b[i]
		d += x * x
	}
	return math.Sqrt(d)
}

func toD(v [4]float32) (r [4]float64) {
	for i := range v {
		r[i] = float64(v[i])
	}
	return r
}

func toF(m m4) (f m4f) {
	for i := 0; i < 4; i++ {
		for j := 0; j < 4; j++ {
			f[i][j] = float32(m[i][j])
		}
	}
	return f
}

// randQuat 用四个高斯分量归一化，得到 S^3 上均匀分布的单位四元数。
func randQuat(r *rand.Rand) (q [4]float64) {
	for {
		var n float64
		for i := range q {
			q[i] = r.NormFloat64()
			n += q[i] * q[i]
		}
		if n > 1e-12 {
			s := math.Sqrt(n)
			for i := range q {
				q[i] /= s
			}
			return q
		}
	}
}

// bone 由单位四元数 w,x,y,z 与局部平移构造齐次变换。
func bone(q [4]float64, t [3]float64) m4 {
	w, x, y, z := q[0], q[1], q[2], q[3]
	return m4{
		{1 - 2*(y*y+z*z), 2 * (x*y - w*z), 2 * (x*z + w*y), t[0]},
		{2 * (x*y + w*z), 1 - 2*(x*x+z*z), 2 * (y*z - w*x), t[1]},
		{2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2*(x*x+y*y), t[2]},
		{0, 0, 0, 1},
	}
}

// stat 累积一档链长的统计量。
type stat struct {
	n              int
	trials         int
	sumD, maxD     float64 // 两种 f32 求值顺序的末端位置差
	sumEA, maxEA   float64 // 连乘相对 f64 参考的误差
	sumEB, maxEB   float64 // 逐个相对 f64 参考的误差
	sumD64, maxD64 float64 // f64 下两种顺序之差（应 ~u_f64 量级）
	sumReach       float64
	over           int // 位置差超过一格的样本数
}

func main() {
	trials := flag.Int("trials", 20000, "每档链长的随机链样本数")
	lensFlag := flag.String("lens", "2,4,8", "链长档位，逗号分隔")
	seed := flag.Int64("seed", 1, "随机种子")
	out := flag.String("out", "artifacts/fk-chain", "输出目录")
	grid := flag.Float64("grid", 1.0, "一格对应的位移单位数")
	flag.Parse()

	var lens []int
	for _, s := range strings.Split(*lensFlag, ",") {
		n, err := strconv.Atoi(strings.TrimSpace(s))
		if err != nil || n < 1 {
			fmt.Fprintln(os.Stderr, "非法链长:", s)
			os.Exit(2)
		}
		lens = append(lens, n)
	}

	if err := os.MkdirAll(*out, 0o755); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	csvPath := filepath.Join(*out, "samples.csv")
	f, err := os.Create(csvPath)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	defer f.Close()
	fmt.Fprintln(f, "len,trial,reach,d_product_seq,err_product,err_seq,d_f64_order")

	rng := rand.New(rand.NewSource(*seed))
	p0 := [4]float64{1, 0, 0, 1} // 末端点：最后一节骨骼的骨梢（骨长 1）
	p0f := [4]float32{1, 0, 0, 1}

	stats := make([]stat, len(lens))
	for li, n := range lens {
		st := &stats[li]
		st.n = n
		st.trials = *trials
		for t := 0; t < *trials; t++ {
			bones := make([]m4, n)
			bonesF := make([]m4f, n)
			for i := range bones {
				bones[i] = bone(randQuat(rng), [3]float64{1, 0, 0})
				bonesF[i] = toF(bones[i])
			}

			// f64 参考：两种顺序各算一遍，差值应只剩 f64 舍入。
			// 逐个应用 v←M_i·v 等价于合成矩阵 M_n···M_1，故连乘要前乘累积。
			P := ident()
			for _, b := range bones {
				P = mul(b, P)
			}
			pA64 := apply(P, p0)
			v := p0
			for _, b := range bones {
				v = apply(b, v)
			}
			d64 := dist(pA64, v)

			// f32 连乘：整链合成一个矩阵再作用（与逐个应用同序，前乘累积）。
			Pf := identf()
			for _, b := range bonesF {
				Pf = mulf(b, Pf)
			}
			pA32 := applyf(Pf, p0f)

			// f32 逐个：每节依次作用于点。
			vf := p0f
			for _, b := range bonesF {
				vf = applyf(b, vf)
			}

			dAB := dist(toD(pA32), toD(vf))
			eA := dist(toD(pA32), pA64)
			eB := dist(toD(vf), pA64)
			reach := math.Sqrt(pA64[0]*pA64[0] + pA64[1]*pA64[1] + pA64[2]*pA64[2])

			st.sumD += dAB
			if dAB > st.maxD {
				st.maxD = dAB
			}
			st.sumEA += eA
			if eA > st.maxEA {
				st.maxEA = eA
			}
			st.sumEB += eB
			if eB > st.maxEB {
				st.maxEB = eB
			}
			st.sumD64 += d64
			if d64 > st.maxD64 {
				st.maxD64 = d64
			}
			st.sumReach += reach
			if dAB > *grid {
				st.over++
			}
			fmt.Fprintf(f, "%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g\n", n, t, reach, dAB, eA, eB, d64)
		}
	}

	// 精确性对照：整数矩阵链（旋转取 90 度倍数，平移取整数）在 f32 下无舍入，
	// 两种顺序必须逐位一致——实数域等价的构造性验证。
	exactEqual := exactCheck()

	u := math.Ldexp(1, -24) // binary32 单位舍入 2^-24
	var b strings.Builder
	fmt.Fprintf(&b, "fkerr: 骨骼链两种求值顺序的末端位置差（单位 = 位移单位，骨长 = 1）\n")
	fmt.Fprintf(&b, "trials=%d seed=%d grid=%g u32=2^-24=%.3e\n", *trials, *seed, *grid, u)
	fmt.Fprintf(&b, "exact_check(整数矩阵链, f32 无舍入, 两种顺序逐位一致): %v\n\n", exactEqual)
	fmt.Fprintf(&b, "%4s %12s %12s %12s %12s %12s %12s %12s %8s\n",
		"len", "mean_dAB", "max_dAB", "mean_ePro", "mean_eSeq", "ePro/eSeq", "bound_4nuG", "mean_d64", "over_grid")
	for i := range stats {
		st := &stats[i]
		meanD := st.sumD / float64(st.trials)
		meanEA := st.sumEA / float64(st.trials)
		meanEB := st.sumEB / float64(st.trials)
		meanD64 := st.sumD64 / float64(st.trials)
		meanReach := st.sumReach / float64(st.trials)
		ratio := meanEA / meanEB
		bound := 4 * float64(st.n) * u * (meanReach + 1) // 定理 2/3 的一阶上界 4n·u·G
		fmt.Fprintf(&b, "%4d %12.4e %12.4e %12.4e %12.4e %12.3f %12.4e %12.4e %8d\n",
			st.n, meanD, st.maxD, meanEA, meanEB, ratio, bound, meanD64, st.over)
	}
	fmt.Fprintf(&b, "\nmean_dAB 随链长的增长比: ")
	for i := 1; i < len(stats); i++ {
		prev := stats[i-1].sumD / float64(stats[i-1].trials)
		cur := stats[i].sumD / float64(stats[i].trials)
		fmt.Fprintf(&b, "n=%d→%d: ×%.2f  ", stats[i-1].n, stats[i].n, cur/prev)
	}
	fmt.Fprintf(&b, "\n")
	fmt.Fprintf(&b, "\n说明: dAB 为 f32 连乘与逐个应用末端位置的欧氏距离; ePro/eSeq 为各自相对 f64 参考的误差;\n")
	fmt.Fprintf(&b, "bound_4nuG 为理论一阶上界 4·n·u32·(reach+1); over_grid 为 dAB 超过一格(%g 单位)的样本数。\n", *grid)

	summary := b.String()
	fmt.Print(summary)
	if err := os.WriteFile(filepath.Join(*out, "summary.txt"), []byte(summary), 0o644); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

// exactCheck 用整数值矩阵链验证：无舍入时两种求值顺序逐位一致。
// 交替使用绕 z 轴与绕 x 轴的 90 度旋转（二者不交换），矩阵元全为整数。
func exactCheck() bool {
	rz := m4{
		{0, -1, 0, 1},
		{1, 0, 0, 0},
		{0, 0, 1, 0},
		{0, 0, 0, 1},
	}
	rx := m4{
		{1, 0, 0, 1},
		{0, 0, -1, 0},
		{0, 1, 0, 0},
		{0, 0, 0, 1},
	}
	p0 := [4]float64{1, 0, 0, 1}
	p0f := [4]float32{1, 0, 0, 1}

	P64 := ident()
	v64 := p0
	Pf := identf()
	vf := p0f
	for i := 0; i < 8; i++ {
		b := rz
		if i%2 == 1 {
			b = rx
		}
		bf := toF(b)
		P64 = mul(b, P64)
		v64 = apply(b, v64)
		Pf = mulf(bf, Pf)
		vf = applyf(bf, vf)
	}
	pA64 := apply(P64, p0)
	pA32 := applyf(Pf, p0f)
	// f64 两种顺序一致，f32 两种顺序一致，且 f32 与 f64 一致（全部精确）。
	return pA64 == v64 && pA32 == vf && toD(pA32) == pA64
}
