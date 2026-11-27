// Package simplify 做关键帧折线的变差压缩，并给出控制点数的变差记账下界。
//
// 姿态空间取各骨骼单位四元数的乘积空间，两姿态距离取各骨骼短弧夹角的最大值
// （即最大姿态夹角）。折线总变差按相邻关键帧连线（姿态测地距离）累加。
package simplify

import (
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// PoseAngle 返回两姿态的最大骨骼旋转夹角（弧度），作为逐帧误差度量。
func PoseAngle(a, b model.Pose) float64 {
	m := 0.0
	for j := range a.Rot {
		if d := quat.Angle(a.Rot[j], b.Rot[j]); d > m {
			m = d
		}
	}
	return m
}

// TotalVariation 折线总变差：相邻关键帧姿态夹角逐段累加。
func TotalVariation(keys []model.Key) float64 {
	tv := 0.0
	for i := 1; i < len(keys); i++ {
		tv += PoseAngle(keys[i-1].Pose, keys[i].Pose)
	}
	return tv
}

// SegmentLowerBound 是变差记账模型给出的段数下界 ceil(TV/eps)。
// 每段变差预算为 eps，段数不可能低于总变差除以单段预算。
func SegmentLowerBound(tv, eps float64) int {
	if tv <= 0 {
		return 0
	}
	return int(math.Ceil(tv/eps - 1e-12))
}

// ControlLowerBound 是控制点数下界：单帧 clip 只需一个控制点，
// 否则 k 段折线需要 k+1 个控制点。
func ControlLowerBound(keys []model.Key, eps float64) int {
	if len(keys) <= 1 {
		return len(keys)
	}
	return SegmentLowerBound(TotalVariation(keys), eps) + 1
}

// Block 描述贪心切分后的一个变差块（对应压缩折线的一段）。
type Block struct {
	Start     int     // 块内首帧下标
	End       int     // 块内末帧下标（下一个控制点）
	Variation float64 // 块内原始折线变差
	Overflow  bool    // 单帧步长本身超过 eps，块无法再切分
}

// Fit 是一次变差压缩分析的结果。
type Fit struct {
	Eps           float64 // 允许误差（弧度）
	TV            float64 // 原始折线总变差
	Anchors       []int   // 合并后控制点在关键帧序列中的下标
	Blocks        []Block // 合并后的块
	GreedyAnchors []int   // 合并前纯贪心切分的控制点
	GreedySegs    int     // 合并前纯贪心段数
	SegLB         int     // 段数下界 ceil(TV/eps)
	CtlLB         int     // 控制点数下界
	SegRatio      float64 // 合并后段数 / 段数下界
	CtlRatio      float64 // 合并后控制点数 / 控制点数下界
	MaxErr        float64 // 压缩折线在原始关键帧上的最大姿态夹角误差
	OverflowEdges int     // 步长 >= eps 的边数，解释比值超过二的来源
}

// Controls 返回控制点数。
func (f Fit) Controls() int { return len(f.Anchors) }

// Greedy 以变差预算 eps 贪心切分：从当前控制点起不断纳入下一帧，
// 一旦块变差超过 eps 就在前一帧切一刀；单帧步长本身超 eps 的超长边
// 独立成段。返回控制点下标，首尾帧必入选。
//
// 变差预算只是误差的充分条件（块变差 ≤ eps ⇒ 块内最大误差 ≤ eps），
// 并非必要条件。直线测地弧的块变差可以远超 eps 而误差为零，因此
// Analyze 会再做一次按真实最大误差的合并，得到更省控制点的拟合。
func Greedy(keys []model.Key, eps float64) ([]int, []Block) {
	if len(keys) == 0 {
		return nil, nil
	}
	anchors := []int{0}
	var blocks []Block
	start := 0
	blockVar := 0.0
	overflow := false
	flush := func(end int, ov bool) {
		blocks = append(blocks, Block{Start: start, End: end, Variation: blockVar, Overflow: ov})
		if end != anchors[len(anchors)-1] {
			anchors = append(anchors, end)
		}
	}
	for j := 1; j < len(keys); j++ {
		step := PoseAngle(keys[j-1].Pose, keys[j].Pose)
		// 单条边本身已超预算：它无法再切分。先在 j-1 收口当前块，
		// 再让这条超长边独立成段，避免块变差远超 eps 而破坏误差保证。
		if step >= eps {
			if j-1 >= start && (j-1 > start || blockVar > 0) {
				flush(j-1, overflow)
			}
			blocks = append(blocks, Block{Start: j - 1, End: j, Variation: step, Overflow: true})
			anchors = append(anchors, j)
			start = j
			blockVar = 0
			overflow = false
			continue
		}
		if blockVar+step > eps && j > start+1 {
			// 再加这一帧就超预算：在 j-1 处收口、下刀。
			flush(j-1, overflow)
			start = j - 1
			blockVar = step
			overflow = false
			continue
		}
		blockVar += step
	}
	if len(keys) > 1 {
		flush(len(keys)-1, overflow)
	}
	return anchors, blocks
}

// segmentError 计算用端点连线（逐骨骼 slerp）拟合 keys[a..b] 的最大姿态夹角。
func segmentError(keys []model.Key, a, b int) float64 {
	m := 0.0
	for j := a; j <= b; j++ {
		u := 0.0
		if b > a {
			u = float64(j-a) / float64(b-a)
		}
		got := chordPose(keys[a].Pose, keys[b].Pose, u)
		if d := PoseAngle(got, keys[j].Pose); d > m {
			m = d
		}
	}
	return m
}

// Merge 在保证每段在原始关键帧上的最大误差不超过 eps 的前提下，
// 反复合并相邻块。低转角（近似测地）区域会被并成一整段，因而不会被
// 变差记账下界高估；高转角区整段误差超 eps 时无法合并，保留独立段。
// 注意：含超长边不代表不可合并——只要合并后整段最大误差仍 ≤ eps 即可。
// 返回合并后的控制点下标与块列表。
func Merge(keys []model.Key, eps float64, anchors []int, blocks []Block) ([]int, []Block) {
	if len(anchors) <= 2 {
		return anchors, blocks
	}
	cur := append([]int(nil), anchors...)
	var outBlocks []Block
	i := 0
	for i < len(cur)-1 {
		a := cur[i]
		j := i + 1
		// 在误差允许下尽量把右端点向右推。
		for j+1 < len(cur) && segmentError(keys, a, cur[j+1]) <= eps+1e-12 {
			j++
		}
		b := cur[j]
		blockVar := 0.0
		ov := false
		for k := a + 1; k <= b; k++ {
			s := PoseAngle(keys[k-1].Pose, keys[k].Pose)
			blockVar += s
			if s >= eps {
				ov = true
			}
		}
		outBlocks = append(outBlocks, Block{Start: a, End: b, Variation: blockVar, Overflow: ov})
		i = j
	}
	out := make([]int, 0, len(outBlocks)+1)
	out = append(out, outBlocks[0].Start)
	for _, bl := range outBlocks {
		out = append(out, bl.End)
	}
	return out, outBlocks
}

// chordPose 取两控制点姿态连线上参数 u 处的姿态：逐骨骼短弧 slerp。
func chordPose(a, b model.Pose, u float64) model.Pose {
	out := model.NewPose(len(a.Rot))
	for j := range a.Rot {
		out.Rot[j] = quat.Slerp(a.Rot[j], b.Rot[j], u)
		for k := 0; k < 3; k++ {
			out.Pos[j][k] = a.Pos[j][k] + (b.Pos[j][k]-a.Pos[j][k])*u
		}
	}
	return out
}

// MaxKeyError 计算控制点折线在原始关键帧上的最大姿态夹角误差。
// 每块内按帧序参数 u 取两控制点连线上的姿态与原姿态比较。
func MaxKeyError(keys []model.Key, anchors []int) float64 {
	m := 0.0
	for i := 0; i+1 < len(anchors); i++ {
		a, b := anchors[i], anchors[i+1]
		for j := a; j <= b; j++ {
			u := 0.0
			if b > a {
				u = float64(j-a) / float64(b-a)
			}
			got := chordPose(keys[a].Pose, keys[b].Pose, u)
			if d := PoseAngle(got, keys[j].Pose); d > m {
				m = d
			}
		}
	}
	return m
}

// Analyze 对给定关键帧序列与允许误差 eps 做完整的下界与贪心拟合分析。
func Analyze(keys []model.Key, eps float64) Fit {
	tv := TotalVariation(keys)
	greedyAnchors, greedyBlocks := Greedy(keys, eps)
	anchors, blocks := Merge(keys, eps, greedyAnchors, greedyBlocks)
	overflow := 0
	for i := 1; i < len(keys); i++ {
		if PoseAngle(keys[i-1].Pose, keys[i].Pose) >= eps {
			overflow++
		}
	}
	f := Fit{
		Eps:           eps,
		TV:            tv,
		Anchors:       anchors,
		Blocks:        blocks,
		GreedyAnchors: greedyAnchors,
		GreedySegs:    len(greedyAnchors) - 1,
		SegLB:         SegmentLowerBound(tv, eps),
		MaxErr:        MaxKeyError(keys, anchors),
		OverflowEdges: overflow,
	}
	if len(keys) <= 1 {
		f.CtlLB = len(keys)
	} else {
		f.CtlLB = f.SegLB + 1
	}
	if f.SegLB > 0 {
		f.SegRatio = float64(len(anchors)-1) / float64(f.SegLB)
	}
	if f.CtlLB > 0 {
		f.CtlRatio = float64(len(anchors)) / float64(f.CtlLB)
	}
	return f
}
