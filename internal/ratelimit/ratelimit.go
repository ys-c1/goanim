// Package ratelimit 在角速度峰值上限下求分段播放速率的最优分配。
//
// 一条动作按时长均分为若干段，第 k 段原时长 d_k，峰值角速度 w_k，
// 播放速率 r_k（r>1 加速、r<1 减速）。约束为 w_k*r_k <= L，
// 输出总时长 T = Σ d_k / r_k。目标是最小化 T。
package ratelimit

import (
	"fmt"
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

const rad2deg = 180.0 / math.Pi

// Segment 是一段连续帧区间（帧区间为 [StartFrame, EndFrame)）。
type Segment struct {
	Index      int
	StartFrame int
	EndFrame   int
	SpeedDeg   []float64 // 区间内每个帧间隔的角速度（度/秒），跨骨骼取最大
	PeakDeg    float64   // 区间峰值角速度（度/秒）
	OverFrames int       // 按原速率播放时，角速度严格超过上限的帧间隔数
	PeakExcess float64   // 峰值超出量（度/秒），未超限为 0
}

// Plan 是一次分段速率分配的完整结果。
type Plan struct {
	LimitDeg      float64   // 角速度上限 L（度/秒）
	SegmentCount  int
	FrameInterval float64 // 帧间隔 dt（秒）
	TotalDuration float64 // 动作原时长（秒）

	Segments []Segment

	// 最优分段解：r_k = L / w_k（每段都刚好顶到上限）。
	Rates []float64
	// 每段速率不超过 1（只许减速）的工程化变体。
	RatesCapped []float64

	// 单一时速率：r = L / max_k w_k，全程一刀切。
	UniformRate float64

	DurationSegment float64 // 分段解总时长（秒）
	DurationCapped  float64 // 只减速变体总时长（秒）
	DurationUniform float64 // 单一时速率总时长（秒）
}

// AngularSpeeds 逐帧间隔计算角速度（度/秒），跨骨骼取最大值。
// 相邻两位姿 q_a、q_b 的夹角为 quat.Angle（弧度，自动取短弧），
// 除以帧间隔 dt 得到该帧的角速度，单位换算成度/秒。
func AngularSpeeds(a, b model.Pose, dt float64) (float64, error) {
	if dt <= 0 {
		return 0, fmt.Errorf("帧间隔必须为正: dt=%v", dt)
	}
	if len(a.Rot) != len(b.Rot) {
		return 0, fmt.Errorf("骨骼数不一致: %d != %d", len(a.Rot), len(b.Rot))
	}
	peak := 0.0
	for j := range a.Rot {
		w := quat.Angle(a.Rot[j], b.Rot[j]) / dt * rad2deg
		if w > peak {
			peak = w
		}
	}
	return peak, nil
}

// ClipSpeeds 返回整条动作每个帧间隔的角速度（度/秒）。
func ClipSpeeds(keys []model.Key, dt float64) ([]float64, error) {
	if len(keys) < 2 {
		return nil, fmt.Errorf("关键帧不足: %d", len(keys))
	}
	out := make([]float64, len(keys)-1)
	for i := 0; i+1 < len(keys); i++ {
		w, err := AngularSpeeds(keys[i].Pose, keys[i+1].Pose, dt)
		if err != nil {
			return nil, err
		}
		out[i] = w
	}
	return out, nil
}

// Partition 把 nFrames 个帧间隔等长切成 s 段，返回每段的 [起, 止) 帧边界。
// 除不尽时前面的段多分一个帧间隔。
func Partition(nFrames, s int) ([][2]int, error) {
	if s <= 0 || s > nFrames {
		return nil, fmt.Errorf("段数非法: 帧间隔=%d 段数=%d", nFrames, s)
	}
	bounds := make([][2]int, s)
	base, extra := nFrames/s, nFrames%s
	start := 0
	for k := 0; k < s; k++ {
		size := base
		if k < extra {
			size++
		}
		bounds[k] = [2]int{start, start + size}
		start += size
	}
	return bounds, nil
}

// Allocate 按角速度上限 limitDeg（度/秒）做分段速率分配。
//
// 最优性：总时长 T(r)=Σ d_k/r_k 对每个 r_k 严格递减，
// 可行域为 0 < r_k <= L/w_k，故最优点在每个约束的边界上，
// 即 r_k* = L/w_k，每段都刚好顶到上限。
func Allocate(speeds []float64, dt, limitDeg float64, segments int) (*Plan, error) {
	if len(speeds) == 0 {
		return nil, fmt.Errorf("角速度序列为空")
	}
	if limitDeg <= 0 {
		return nil, fmt.Errorf("角速度上限必须为正: %v", limitDeg)
	}
	bounds, err := Partition(len(speeds), segments)
	if err != nil {
		return nil, err
	}

	plan := &Plan{
		LimitDeg:      limitDeg,
		SegmentCount:  segments,
		FrameInterval: dt,
		TotalDuration: float64(len(speeds)) * dt,
		Segments:      make([]Segment, segments),
		Rates:         make([]float64, segments),
		RatesCapped:   make([]float64, segments),
	}

	globalPeak := 0.0
	for k, b := range bounds {
		seg := Segment{Index: k, StartFrame: b[0], EndFrame: b[1]}
		seg.SpeedDeg = speeds[b[0]:b[1]]
		peak := 0.0
		for _, w := range seg.SpeedDeg {
			if w > peak {
				peak = w
			}
			if w > limitDeg {
				seg.OverFrames++
				if e := w - limitDeg; e > seg.PeakExcess {
					seg.PeakExcess = e
				}
			}
		}
		seg.PeakDeg = peak
		plan.Segments[k] = seg
		if peak > globalPeak {
			globalPeak = peak
		}
	}

	// 分段最优解与只减速变体；同时累加两种总时长。
	for k, seg := range plan.Segments {
		r := limitDeg / seg.PeakDeg
		plan.Rates[k] = r
		plan.RatesCapped[k] = math.Min(r, 1.0)
		dk := float64(seg.EndFrame-seg.StartFrame) * dt
		plan.DurationSegment += dk / r
		plan.DurationCapped += dk / plan.RatesCapped[k]
	}

	// 单一时速率：由全片峰值决定，一刀切。
	plan.UniformRate = limitDeg / globalPeak
	plan.DurationUniform = plan.TotalDuration / plan.UniformRate
	return plan, nil
}

// Reduction 返回分段解相对单一时速率的总时长缩短比例（0~1）。
func (p *Plan) Reduction() float64 {
	return 1 - p.DurationSegment/p.DurationUniform
}

// ReductionCapped 返回只减速变体相对单一时速率的缩短比例。
func (p *Plan) ReductionCapped() float64 {
	return 1 - p.DurationCapped/p.DurationUniform
}

// AxisAngle 构造绕单位轴 axis 转 angle（弧度）的四元数，供合成动作使用。
func AxisAngle(axis [3]float64, angle float64) quat.Q {
	n := math.Sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2])
	if n == 0 {
		return quat.Identity()
	}
	h := angle / 2
	s := math.Sin(h) / n
	return quat.Q{
		W: math.Cos(h),
		X: axis[0] * s,
		Y: axis[1] * s,
		Z: axis[2] * s,
	}
}
