// Package sign 在关键帧的符号选择 {+1,-1} 上做最优决策。
//
// 同一个姿态对应两个单位四元数 q 与 -q：把任一向量按二者旋转结果相同
// （quat.Q.Rotate）。关键帧因此可以任意存成 q 或 -q，姿态不变，
// 但按坐标插值的路径长度会变。
//
// 每帧独立选代表（例如各自规范化到 w>=0）会让相邻两帧的正负跳变。
// 若插值按代表坐标行走（逐帧 lerp/nlerp、量化轨道、GPU 插值等，
// 不做内积符号判断），跳变处会走 2π-θ 的长弧而不是 θ，绕行角累计可达
// 360° 的整数倍。把每帧符号写成一列 0/1 决策变量 s[i]，整条路径的总转角
// 就是相邻两项代价之和 Σ w(s[i-1],s[i])，w 为选定代表间的四元数球面角。
//
// 这是链式成对代价的优化问题，用按相邻关系的动态规划（Viterbi）递推求解。
// 逐帧贪心（每帧只看自己的 w 正负）不看相邻关系，可能在每个边界都制造
// 一次符号跳变，因此不最优。对两条状态、代价只依赖相邻两项的链，
// 每段的代价下界都是姿态短弧角 θ；沿链传播符号可同时取到所有下界，
// 所以递推最优解等于沿链传播的解（见 quat.SignsPropagate）。
package sign

import (
	"math"

	"goanim/internal/quat"
)

// Choice 是一套符号选择的结果。
type Choice struct {
	Bits  []int     // 每帧符号：0 表示 +keys[i]，1 表示 -keys[i]
	Sel   []quat.Q  // 选定符号后的代表
	Steps []float64 // 每段插值路径转角（弧度），长度 n-1
	Total float64   // 所有路径转角之和（弧度）
}

// Path 按 bits 选代表，并累加逐段球面角 RawTurn。
// 选对符号时每段 RawTurn 退化为姿态短弧角 Turn，总转角等于姿态路径长度；
// 符号跳变处 RawTurn=2π-θ，多出的 2π 即绕行。
func Path(keys []quat.Q, bits []int) Choice {
	sel := quat.ApplySigns(keys, bits)
	steps := make([]float64, 0, len(sel))
	total := 0.0
	for i := 0; i+1 < len(sel); i++ {
		w := quat.RawTurn(sel[i], sel[i+1])
		steps = append(steps, w)
		total += w
	}
	return Choice{Bits: append([]int(nil), bits...), Sel: sel, Steps: steps, Total: total}
}

// Greedy 是逐帧独立的代表选择：每帧取 w>=0 的那个四元数，
// 再把首帧统一为 +keys[0]（全体同时取反不改变任何一段的转角）。
// 它等价于“每帧各自规范化”，不参考相邻帧。
func Greedy(keys []quat.Q) Choice {
	bits := quat.CanonicalSigns(keys)
	if len(bits) > 0 && bits[0] == 1 {
		for i := range bits {
			bits[i] = 1 - bits[i]
		}
	}
	return Path(keys, bits)
}

// Propagate 沿链传播符号（等价于对姿态路径取到理论下界的唯一解），
// 用作递推结果的对照。
func Propagate(keys []quat.Q) Choice {
	return Path(keys, quat.SignsPropagate(keys))
}

// Optimal 用相邻关系递推求总转角最小的符号序列。
func Optimal(keys []quat.Q) Choice {
	return Path(keys, OptimalBits(keys))
}

// OptimalBits 返回最优 0/1 符号序列。
// 首帧固定为 0（全体同时取反不改变任何一步的转角），状态只有 {0,1}，
// 转移代价为选定代表间的 RawTurn，用 Viterbi 递推。
func OptimalBits(keys []quat.Q) []int {
	n := len(keys)
	if n == 0 {
		return nil
	}
	if n == 1 {
		return []int{0}
	}
	const inf = math.MaxFloat64 / 4
	dp := [2]float64{0, inf} // 下标即 bit；首帧固定 0
	back := make([][2]int, n)
	back[0] = [2]int{-1, -1}
	for i := 1; i < n; i++ {
		nd := [2]float64{inf, inf}
		for cur := 0; cur < 2; cur++ {
			for prev := 0; prev < 2; prev++ {
				if dp[prev] >= inf {
					continue
				}
				c := dp[prev] + edge(keys, i-1, i, prev, cur)
				if c < nd[cur]-1e-12 {
					nd[cur], back[i][cur] = c, prev
				}
			}
		}
		dp = nd
	}
	cur := 0
	if dp[1] < dp[0]-1e-12 {
		cur = 1
	}
	bits := make([]int, n)
	for i := n - 1; i >= 0; i-- {
		bits[i] = cur
		if i > 0 {
			cur = back[i][cur]
		}
	}
	return bits
}

// edge 是相邻两帧在给定符号下的球面角代价。
func edge(keys []quat.Q, i, j, bi, bj int) float64 {
	a, b := keys[i], keys[j]
	if bi == 1 {
		a = a.Neg()
	}
	if bj == 1 {
		b = b.Neg()
	}
	return quat.RawTurn(a, b)
}

// TotalDeg 返回总转角（度）。
func (c Choice) TotalDeg() float64 { return c.Total * 180 / math.Pi }

// StepsDeg 返回每段转角（度）。
func (c Choice) StepsDeg() []float64 {
	out := make([]float64, len(c.Steps))
	for i, s := range c.Steps {
		out[i] = s * 180 / math.Pi
	}
	return out
}

// CumulativeDeg 返回沿插值路径逐帧累计的转角（度），首项为 0，长度 n。
func (c Choice) CumulativeDeg() []float64 {
	out := make([]float64, len(c.Steps)+1)
	for i, s := range c.Steps {
		out[i+1] = out[i] + s*180/math.Pi
	}
	return out
}

// BitsString 把符号序列写成 "0100"。
func (c Choice) BitsString() string {
	b := make([]byte, len(c.Bits))
	for i, x := range c.Bits {
		b[i] = byte('0' + x)
	}
	return string(b)
}
