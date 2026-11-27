package api

import (
	"fmt"
	"math"

	"goanim/internal/quant"
)

// Joint 是参与位数分配的关节：Amp 是角度半量程（度）。
type Joint = quant.Joint

// BudgetOptions 是定点数量化的位数预算。
type BudgetOptions struct {
	Budget  int // 总位数
	MinBits int // 每个关节至少分到的位数
}

// DefaultBudgetOptions 返回默认预算参数：总 32 位，每关节至少 1 位。
func DefaultBudgetOptions() BudgetOptions { return BudgetOptions{Budget: 32, MinBits: 1} }

func (o BudgetOptions) validate(n int) error {
	if o.MinBits < 0 || o.MinBits > quant.MaxBits {
		return fmt.Errorf("%w: MinBits=%d", ErrBadOption, o.MinBits)
	}
	if o.Budget > quant.MaxBits || o.Budget < n*o.MinBits {
		return fmt.Errorf("%w: Budget=%d，%d 个关节各至少 %d 位", ErrBadOption, o.Budget, n, o.MinBits)
	}
	return nil
}

// StandardProfile 返回固定档位的关节半量程（度）：
//
//	4 关节：180 120 60 30
//	8 关节：180 150 120 90 60 45 30 15
//
// 第一根关节取满量程 ±180°，其余按递减幅度分布，用于复现实验。
func StandardProfile(bones int) ([]Joint, error) {
	var amps []float64
	switch bones {
	case 4:
		amps = []float64{180, 120, 60, 30}
	case 8:
		amps = []float64{180, 150, 120, 90, 60, 45, 30, 15}
	default:
		return nil, fmt.Errorf("%w: 档位只有 4 与 8，得到 %d", ErrBadOption, bones)
	}
	js := make([]Joint, len(amps))
	for i, a := range amps {
		js[i] = Joint{Name: fmt.Sprintf("j%d", i), Amp: a}
	}
	return js, nil
}

// QuantError 返回 b 位定点数在 ±amp 度量程上的最大舍入误差（度），
// 即半步长 amp / 2^b。每多一位，误差减半。
func QuantError(amp float64, bits int) float64 { return quant.BitsError(amp, bits) }

// JointBudget 是一个关节的分配结果。
type JointBudget struct {
	Name string  // 关节名
	Amp  float64 // 半量程（度）
	Bits int     // 分配到的位数
	Err  float64 // 最大舍入误差 A/2^b（度）
	Cost float64 // Err^2（度^2）
}

// BudgetPlan 是一套完整分配。
type BudgetPlan struct {
	Name   string        // optimal | equal
	Budget int           // 总位数
	Joints []JointBudget // 每个关节的结果
	Cost   float64       // 误差平方和 sum Err^2（度^2）
	Total  float64       // 总误差 sqrt(Cost)（度）
}

func makePlan(name string, js []Joint, bits []int, budget int) (BudgetPlan, error) {
	sum, err := quant.Cost(js, bits)
	if err != nil {
		return BudgetPlan{}, err
	}
	p := BudgetPlan{Name: name, Budget: budget, Cost: sum, Total: math.Sqrt(sum)}
	p.Joints = make([]JointBudget, len(js))
	for i, j := range js {
		e := quant.BitsError(j.Amp, bits[i])
		p.Joints[i] = JointBudget{Name: j.Name, Amp: j.Amp, Bits: bits[i], Err: e, Cost: e * e}
	}
	return p, nil
}

// AllocateBudget 在总位数预算下给出两套分配，供对照：
//
//	optimal —— 最小化误差平方和的整数精确最优（动态规划）
//	equal   —— 各关节平均分配，余数给半量程最大的关节
//
// 最优解满足连续松弛的注水律 b_i = B/n + log2(A_i/G)，整数化后各关节
// 的误差幅度 e_i 仍大致齐平。总误差按 E = sqrt(sum e_i^2) 计算，度。
func AllocateBudget(profile []Joint, opt BudgetOptions) (optimal, equal BudgetPlan, err error) {
	if err := opt.validate(len(profile)); err != nil {
		return BudgetPlan{}, BudgetPlan{}, err
	}
	optimalBits, err := quant.AllocateOptimal(profile, opt.Budget, opt.MinBits)
	if err != nil {
		return BudgetPlan{}, BudgetPlan{}, err
	}
	equalBits, err := quant.AllocateEqual(profile, opt.Budget, opt.MinBits)
	if err != nil {
		return BudgetPlan{}, BudgetPlan{}, err
	}
	if optimal, err = makePlan("optimal", profile, optimalBits, opt.Budget); err != nil {
		return BudgetPlan{}, BudgetPlan{}, err
	}
	if equal, err = makePlan("equal", profile, equalBits, opt.Budget); err != nil {
		return BudgetPlan{}, BudgetPlan{}, err
	}
	return optimal, equal, nil
}

// WaterfillBits 返回连续松弛下的最优位数 b_i = B/n + log2(A_i/G)，
// 其中 G 是半量程的几何平均。结果之和精确为 budget。
func WaterfillBits(profile []Joint, budget int) ([]float64, error) {
	return quant.Waterfill(profile, budget)
}

// WaterfillRatio 返回连续松弛最优与均分的误差平方和之比 G^2/R^2，
// G 为半量程几何平均，R 为其均方根。由 AM-GM 该值 <= 1，
// 即按幅度高次幂注水（此处为二次）总能压低总误差。
func WaterfillRatio(profile []Joint) (float64, error) {
	return quant.WaterfillGain(profile)
}
