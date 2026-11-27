// 混合树分层混合 vs 一次全量混合的偏差实验。
// 固定叶子数 N=4096，层数 L 取 2/4/8，对应分支度 b=N^(1/L)=64/8/2。
// 每个内部节点的局部权重按 8-bit 定点量化（q=1/256）后重新归一，
// 由此产生“各层权重偏差”：量化后的局部权重驱动分层 slerp 混合；
// 全量真值权重取量化前局部权重沿树连乘，做一次性加权混合。
package main

import (
	"fmt"
	"math"
	"math/rand"
	"os"

	"goanim/internal/quat"
)

const (
	leafN     = 4096 // 叶子数，三档共用
	bits      = 8    // 局部权重量化位数
	trials    = 30
	bones     = 16
	maxSpread = 60.0 * math.Pi / 180.0 // 单关节叶子姿态最大散布（弧度）
)

// node 是混合树节点。叶子节点 child 为空。
type node struct {
	child    []*node
	localRaw []float64 // 量化前局部权重
	localQ   []float64 // 量化并重新归一后的局部权重
	shareRaw float64   // 该节点在父层拿到的未量化份额
	shareQ   float64   // 量化份额
}

// randomQuat 生成绕随机轴、夹角在 [0,maxSpread] 的单位四元数。
func randomQuat(rng *rand.Rand) quat.Q {
	x, y, z := rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64()
	n := math.Sqrt(x*x + y*y + z*z)
	if n == 0 {
		return quat.Identity()
	}
	x, y, z = x/n, y/n, z/n
	angle := rng.Float64() * maxSpread
	h := angle / 2
	s := math.Sin(h)
	return quat.Q{W: math.Cos(h), X: x * s, Y: y * s, Z: z * s}
}

// quantize 把一组和为 1 的局部权重按 8-bit 定点量化后重新归一，
// 返回量化权重与重新归一后的最大单点绝对偏差。
func quantize(w []float64) ([]float64, float64) {
	q := 1.0 / float64(int(1)<<bits)
	out := make([]float64, len(w))
	sum := 0.0
	for i, x := range w {
		c := math.Round(x / q)
		if c < 1 {
			c = 1
		}
		out[i] = c * q
		sum += out[i]
	}
	maxErr := 0.0
	for i := range out {
		out[i] /= sum
		maxErr = math.Max(maxErr, math.Abs(out[i]-w[i]))
	}
	return out, maxErr
}

// seqSlerp 顺序 slerp 累计，等价于 internal/blend.Mix 的旋转部分。
func seqSlerp(qs []quat.Q, w []float64) quat.Q {
	acc := qs[0]
	used := w[0]
	for i := 1; i < len(qs); i++ {
		if w[i] == 0 {
			continue
		}
		acc = quat.Slerp(acc, qs[i], w[i]/(used+w[i]))
		used += w[i]
	}
	return acc
}

// buildTree 按每层分支度数组 arity（自根向叶）递归构树，覆盖 n 个叶子，
// 返回根与实际层数（叶=1层）。要求 n 等于 arity 各元素之积。
func buildTree(n int, arity []int) (*node, int) {
	if len(arity) == 0 {
		if n != 1 {
			panic("arity 用尽但叶子数不为 1")
		}
		return &node{}, 1
	}
	b := arity[0]
	if n%b != 0 {
		panic("叶子数不能被分支度整除")
	}
	k := n / b
	root := &node{}
	maxDepth := 1
	for i := 0; i < b; i++ {
		ch, d := buildTree(k, arity[1:])
		root.child = append(root.child, ch)
		if d+1 > maxDepth {
			maxDepth = d + 1
		}
	}
	return root, maxDepth
}

// sumArity 计算分支度数组乘积并校验等于 leafN。
func checkArity(arity []int) int {
	n := 1
	for _, b := range arity {
		n *= b
	}
	if n != leafN {
		panic(fmt.Sprintf("分支度乘积 %d != 叶子数 %d", n, leafN))
	}
	return n
}

// assignWeights 自顶向下生成随机局部权重并量化，返回最大单节点局部偏差 δ。
func assignWeights(nd *node, rng *rand.Rand) float64 {
	delta := 0.0
	var walk func(*node)
	walk = func(n *node) {
		if len(n.child) == 0 {
			return
		}
		k := len(n.child)
		raw := make([]float64, k)
		s := 0.0
		for i := range raw {
			raw[i] = rng.Float64()*0.9 + 0.1
			s += raw[i]
		}
		for i := range raw {
			raw[i] /= s
		}
		qw, err := quantize(raw)
		n.localRaw = raw
		n.localQ = qw
		delta = math.Max(delta, err)
		for i, ch := range n.child {
			ch.shareRaw = n.shareRaw * raw[i]
			ch.shareQ = n.shareQ * qw[i]
			walk(ch)
		}
	}
	nd.shareRaw = 1
	nd.shareQ = 1
	walk(nd)
	return delta
}

// collect 收集每个叶子的全量真值权重（未量化连乘）与树有效权重（量化连乘）。
func collect(nd *node, fullW, treeW []float64, idx *int) {
	if len(nd.child) == 0 {
		fullW[*idx] = nd.shareRaw
		treeW[*idx] = nd.shareQ
		*idx++
		return
	}
	for _, ch := range nd.child {
		collect(ch, fullW, treeW, idx)
	}
}

// evalTree 自叶向根做分层 slerp；leafRot 按叶子编号排列。
func evalTree(nd *node, leafRot []quat.Q, idx *int) quat.Q {
	if len(nd.child) == 0 {
		q := leafRot[*idx]
		*idx++
		return q
	}
	qs := make([]quat.Q, len(nd.child))
	for i, ch := range nd.child {
		qs[i] = evalTree(ch, leafRot, idx)
	}
	return seqSlerp(qs, nd.localQ)
}

type result struct {
	L                          int
	arity                      []int
	prodArity                  float64 // 各层分支度乘积（=叶子数）
	sumArity                   float64 // 各层分支度之和（精确界用）
	meanMaxDeg, worstDeg       float64
	meanDelta, worstDelta      float64
	meanE, worstE              float64
	meanTheta                  float64
}

func main() {
	if len(os.Args) > 1 && os.Args[1] == "-adv" {
		mainAdversarial()
		return
	}
	rng := rand.New(rand.NewSource(20261128))
	// 固定叶子数 N=4096。L=8 时二叉需要 12 层，故用混合分支度：
	// 4 层 4 叉 × 4 层 2 叉 = 4^4·2^4 = 4096，恰好 8 层。
	configs := []struct {
		L     int
		arity []int
	}{
		{2, []int{64, 64}},
		{4, []int{8, 8, 8, 8}},
		{8, []int{4, 4, 4, 4, 2, 2, 2, 2}},
	}

	var results []result
	for _, cfg := range configs {
		checkArity(cfg.arity)
		root, depth := buildTree(leafN, cfg.arity)
		L := len(cfg.arity) // 混合层数只计内部混合层，不计叶子层
		if depth != L+1 {
			fmt.Fprintf(os.Stderr, "树深不符: 期望 %d 实际 %d\n", L+1, depth)
			os.Exit(1)
		}
		prod := 1.0
		sum := 0.0
		for _, b := range cfg.arity {
			prod *= float64(b)
			sum += float64(b)
		}
		var sumMax, worst, sumDelta, worstDelta, sumE, worstE, sumTheta float64
		for t := 0; t < trials; t++ {
			leafPoses := make([][]quat.Q, bones)
			var theta float64
			for j := 0; j < bones; j++ {
				leafPoses[j] = make([]quat.Q, leafN)
				for i := range leafPoses[j] {
					leafPoses[j][i] = randomQuat(rng)
				}
				for k := 0; k < 200; k++ {
					a := leafPoses[j][rng.Intn(leafN)]
					b := leafPoses[j][rng.Intn(leafN)]
					theta = math.Max(theta, quat.Angle(a, b))
				}
			}
			sumTheta += theta * 180 / math.Pi

			delta := assignWeights(root, rng)
			sumDelta += delta
			worstDelta = math.Max(worstDelta, delta)

			fullW := make([]float64, leafN)
			treeW := make([]float64, leafN)
			idx := 0
			collect(root, fullW, treeW, &idx)
			fs, ts := 0.0, 0.0
			for i := range fullW {
				fs += fullW[i]
				ts += treeW[i]
			}
			for i := range fullW {
				fullW[i] /= fs
				treeW[i] /= ts
			}
			e := 0.0
			for i := range fullW {
				e += math.Abs(treeW[i] - fullW[i])
			}
			sumE += e
			worstE = math.Max(worstE, e)

			var trialMax float64
			for j := 0; j < bones; j++ {
				ref := seqSlerp(leafPoses[j], fullW)
				k := 0
				got := evalTree(root, leafPoses[j], &k)
				deg := quat.Angle(ref, got) * 180 / math.Pi
				trialMax = math.Max(trialMax, deg)
			}
			// 界校验：单关节夹角 ≤ θ·E（E 为叶子有效权重 L1 偏差），
			// 更松的先验界 θ·(Σb)·q 由汇总表给出。
			limit := theta * 180 / math.Pi * e
			if trialMax > limit+1e-12 {
				fmt.Fprintf(os.Stderr, "越界: L=%d 试验 %d 实测 %.6f > θE界 %.6f\n", L, t, trialMax, limit)
				os.Exit(2)
			}
			sumMax += trialMax
			worst = math.Max(worst, trialMax)
		}
		results = append(results, result{
			L: cfg.L, arity: cfg.arity, prodArity: prod, sumArity: sum,
			meanMaxDeg: sumMax / trials, worstDeg: worst,
			meanDelta: sumDelta / trials, worstDelta: worstDelta,
			meanE: sumE / trials, worstE: worstE,
			meanTheta: sumTheta / trials,
		})
	}

	fmt.Printf("叶子数 N=%d（三档相同），量化 %d bit，q=1/%d，试验 %d 次，骨骼 %d 根\n", leafN, bits, 1<<bits, trials, bones)
	fmt.Println("层数L | 各层分支度 | 叶子数N | 实测最大关节夹角 均值/最差(度) | 局部δ 均值/最差 | 叶子有效权重L1偏差E 均值/最差 | 叶子姿态直径θ(度)")
	for _, r := range results {
		fmt.Printf("%d | %v | %d | %.4f / %.4f | %.2e / %.2e | %.4f / %.4f | %.2f\n",
			r.L, r.arity, int(r.prodArity), r.meanMaxDeg, r.worstDeg, r.meanDelta, r.worstDelta, r.meanE, r.worstE, r.meanTheta)
	}

	fmt.Println("\n理论界对比（度）：")
	fmt.Println("L | N | 几何均值闭式界 θ·L·N^(1/L)·q | 先验界 θ·(Σb_ℓ)·q | 中间界 θ·(Σb_ℓ)·δ̄ | 紧界 θ·Ē | 实测偏差均值")
	for _, r := range results {
		gm := r.meanTheta * float64(r.L) * math.Pow(float64(leafN), 1/float64(r.L)) / float64(1<<bits)
		prior := r.meanTheta * r.sumArity / float64(1<<bits)
		mid := r.meanTheta * r.sumArity * r.meanDelta
		tight := r.meanTheta * r.meanE
		fmt.Printf("%d | %d | %.4f | %.4f | %.4f | %.4f | %.4f\n",
			r.L, leafN, gm, prior, mid, tight, r.meanMaxDeg)
	}

	fmt.Println("\n半对数斜率（d ln(.) / d ln L）：")
	fmt.Println("区间 | 闭式界解析斜率 1-lnN/L | 闭式界差分斜率 | 先验界差分斜率 | 实测差分斜率")
	for i := 1; i < len(results); i++ {
		prev, cur := results[i-1], results[i]
		gmp := prev.meanTheta * float64(prev.L) * math.Pow(float64(leafN), 1/float64(prev.L)) / float64(1<<bits)
		gmc := cur.meanTheta * float64(cur.L) * math.Pow(float64(leafN), 1/float64(cur.L)) / float64(1<<bits)
		bp := prev.meanTheta * prev.sumArity / float64(1<<bits)
		bc := cur.meanTheta * cur.sumArity / float64(1<<bits)
		dLogL := math.Log(float64(cur.L)) - math.Log(float64(prev.L))
		kGM := (math.Log(gmc) - math.Log(gmp)) / dLogL
		kBound := (math.Log(bc) - math.Log(bp)) / dLogL
		kMeas := (math.Log(cur.meanMaxDeg) - math.Log(prev.meanMaxDeg)) / dLogL
		midL := math.Sqrt(float64(prev.L * cur.L)) // 几何中点处的解析斜率
		kAna := 1 - math.Log(float64(leafN))/midL
		fmt.Printf("L %d→%d | %.4f | %.4f | %.4f | %.4f\n", prev.L, cur.L, kAna, kGM, kBound, kMeas)
	}
}
