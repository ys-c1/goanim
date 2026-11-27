// Package quant 研究定点数关节角度在总位数预算下的分配问题。
//
// 每个关节把 [-A_i, A_i] 度映射到 2^b_i 个码点，最大舍入误差是半步长
//
//	e_i = A_i / 2^{b_i}
//
// 每多一位，e_i 减半，误差平方减到四分之一。总误差取各关节独立舍入
// 误差的均方合成 E = sqrt(sum e_i^2)。在 sum b_i = B 的约束下最小化
// E，等价于最小化误差平方和 sum e_i^2；连续松弛的最优解是注水
//
//	b_i = B/n + log2(A_i / G),  G = (prod A_i)^{1/n}
//
// 即所有关节的误差幅度 e_i 齐平。整数位数用动态规划求精确最优。
package quant

import (
	"errors"
	"fmt"
	"math"
)

var ErrBadInput = errors.New("量化参数非法")

// 预算与关节数的上界，保证动态规划是 O(n B^2) 的。
const (
	MaxJoints = 64
	MaxBits   = 1024
)

// Joint 是一个待编码的关节：Amp 是角度量程的半幅（度），Name 仅用于报表。
type Joint struct {
	Name string
	Amp  float64
}

func validateJoints(js []Joint) error {
	if len(js) == 0 || len(js) > MaxJoints {
		return fmt.Errorf("%w: 关节数 %d", ErrBadInput, len(js))
	}
	for i, j := range js {
		if math.IsNaN(j.Amp) || math.IsInf(j.Amp, 0) || j.Amp <= 0 {
			return fmt.Errorf("%w: 关节 %d 半量程 %v", ErrBadInput, i, j.Amp)
		}
	}
	return nil
}

func validateBudget(js []Joint, budget, minBits int) error {
	if err := validateJoints(js); err != nil {
		return err
	}
	if minBits < 0 || minBits > MaxBits {
		return fmt.Errorf("%w: 最少位数 %d", ErrBadInput, minBits)
	}
	if budget < len(js)*minBits || budget > MaxBits {
		return fmt.Errorf("%w: 预算 %d 少于 %d 个关节各 %d 位，或超过 %d",
			ErrBadInput, budget, len(js), minBits, MaxBits)
	}
	return nil
}

// BitsError 返回 b 位定点数在 ±amp 量程上的最大舍入误差（度）。
// 它是量程与码点数之比的半步：BitsError = amp / 2^b。
func BitsError(amp float64, bits int) float64 {
	return amp * math.Exp2(-float64(bits))
}

func term(amp float64, bits int) float64 {
	e := BitsError(amp, bits)
	return e * e
}

// Cost 返回各关节误差平方和 sum e_i^2（度^2）。
func Cost(js []Joint, bits []int) (float64, error) {
	if err := validateJoints(js); err != nil {
		return 0, err
	}
	if len(bits) != len(js) {
		return 0, fmt.Errorf("%w: 位数 %d 个，关节 %d 个", ErrBadInput, len(bits), len(js))
	}
	for i, b := range bits {
		if b < 0 || b > MaxBits {
			return 0, fmt.Errorf("%w: 关节 %d 位数 %d", ErrBadInput, i, b)
		}
	}
	sum := 0.0
	for i := range js {
		sum += term(js[i].Amp, bits[i])
	}
	return sum, nil
}

// TotalError 返回总误差 sqrt(sum e_i^2)（度），即各关节误差的均方合成。
func TotalError(js []Joint, bits []int) (float64, error) {
	sum, err := Cost(js, bits)
	if err != nil {
		return 0, err
	}
	return math.Sqrt(sum), nil
}

// AllocateEqual 均分预算：每个关节取 budget/n 位，余数按半量程从大到小
// 依次补一位。这样对照的基线在整数约束下也尽量强。
func AllocateEqual(js []Joint, budget, minBits int) ([]int, error) {
	if err := validateBudget(js, budget, minBits); err != nil {
		return nil, err
	}
	n := len(js)
	base, rem := budget/n, budget%n
	bits := make([]int, n)
	for i := range bits {
		bits[i] = base
	}
	order := make([]int, n)
	for i := range order {
		order[i] = i
	}
	sortByAmpDesc(js, order)
	for k := 0; k < rem; k++ {
		bits[order[k]]++
	}
	return bits, nil
}

func sortByAmpDesc(js []Joint, idx []int) {
	for i := 1; i < len(idx); i++ {
		for j := i; j > 0; j-- {
			if js[idx[j-1]].Amp >= js[idx[j]].Amp {
				break
			}
			idx[j-1], idx[j] = idx[j], idx[j-1]
		}
	}
}

// AllocateOptimal 求整数位数的精确最优分配，最小化 sum (A_i/2^{b_i})^2，
// 约束 sum b_i = budget 且每个关节至少 minBits 位。
//
// 用动态规划，复杂度 O(n * budget^2)。对本题这类可分离凸代价，逐步把
// 一位预算加到边际收益 A_i^2 (4^-b - 4^-(b+1)) 最大的关节（即整数注水）
// 也得到同一最优解，见 AllocateMarginal。
func AllocateOptimal(js []Joint, budget, minBits int) ([]int, error) {
	if err := validateBudget(js, budget, minBits); err != nil {
		return nil, err
	}
	n := len(js)
	const inf = math.MaxFloat64
	dp := make([][]float64, n+1)
	choice := make([][]int, n+1)
	for i := 0; i <= n; i++ {
		dp[i] = make([]float64, budget+1)
		choice[i] = make([]int, budget+1)
		for j := 0; j <= budget; j++ {
			dp[i][j] = inf
		}
	}
	dp[0][0] = 0
	for i := 0; i < n; i++ {
		amp := js[i].Amp
		for used := 0; used <= budget; used++ {
			if dp[i][used] == inf {
				continue
			}
			// 给后面 n-i-1 个关节各留 minBits 位。
			maxb := budget - used - minBits*(n-i-1)
			for b := minBits; b <= maxb; b++ {
				c := dp[i][used] + term(amp, b)
				if c < dp[i+1][used+b] {
					dp[i+1][used+b] = c
					choice[i+1][used+b] = b
				}
			}
		}
	}
	if dp[n][budget] == inf {
		return nil, fmt.Errorf("%w: 预算 %d 无可行分配", ErrBadInput, budget)
	}
	bits := make([]int, n)
	used := budget
	for i := n; i > 0; i-- {
		b := choice[i][used]
		bits[i-1] = b
		used -= b
	}
	return bits, nil
}

// AllocateMarginal 是整数注水：先给每个关节 minBits 位，再把余下的预算
// 逐位分配给边际收益最大的关节。对可分离凸的平方误差它和
// AllocateOptimal 同解，但本包以动态规划为准，此函数用于交叉验证。
func AllocateMarginal(js []Joint, budget, minBits int) ([]int, error) {
	if err := validateBudget(js, budget, minBits); err != nil {
		return nil, err
	}
	bits := make([]int, len(js))
	for i := range bits {
		bits[i] = minBits
	}
	for k := len(js) * minBits; k < budget; k++ {
		best, bi := -1.0, 0
		for i, j := range js {
			d := j.Amp * j.Amp * (math.Exp2(-2*float64(bits[i])) - math.Exp2(-2*float64(bits[i]+1)))
			if d > best {
				best, bi = d, i
			}
		}
		bits[bi]++
	}
	return bits, nil
}

// GeometricMean 返回各关节半量程的几何平均 G。
func GeometricMean(js []Joint) (float64, error) {
	if err := validateJoints(js); err != nil {
		return 0, err
	}
	s := 0.0
	for _, j := range js {
		s += math.Log(j.Amp)
	}
	return math.Exp(s / float64(len(js))), nil
}

// Waterfill 返回连续松弛的最优位数
//
//	b_i = B/n + log2(A_i / G)
//
// 它精确满足 sum b_i = B。所有关节的误差幅度 e_i = A_i 2^-b_i 都等于
// e* = G * 2^(-B/n)，这就是注水解：在幅度域上把各关节拉到同一水位。
func Waterfill(js []Joint, budget int) ([]float64, error) {
	if err := validateJoints(js); err != nil {
		return nil, err
	}
	g, err := GeometricMean(js)
	if err != nil {
		return nil, err
	}
	n := len(js)
	bits := make([]float64, n)
	for i, j := range js {
		bits[i] = float64(budget)/float64(n) + math.Log2(j.Amp/g)
	}
	return bits, nil
}

// WaterfillGain 返回连续松弛最优与均分的误差平方和之比 G^2 / R^2，
// 其中 R 是半量程的均方根值。由 AM-GM，该比值 <= 1，当且仅当各关节
// 半量程相等时取 1。
func WaterfillGain(js []Joint) (float64, error) {
	if err := validateJoints(js); err != nil {
		return 0, err
	}
	g, err := GeometricMean(js)
	if err != nil {
		return 0, err
	}
	ss := 0.0
	for _, j := range js {
		ss += j.Amp * j.Amp
	}
	rms := math.Sqrt(ss / float64(len(js)))
	return g / rms * (g / rms), nil
}
