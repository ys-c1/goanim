// Package twobone 在 ik.TwoBone 标量肘关节角之外，提供带肘部朝向的
// 三维两骨解析 IK，用于分析两个解析分支在目标轨迹上的切换行为。
package twobone

import (
	"math"

	"goanim/internal/vec3"
)

// 分支号：+1 / -1 分别对应 pole 两侧的两个解析解；0 表示两解重合（奇异点）。
const (
	BranchPlus  = 1
	BranchMinus = -1
	BranchCoinc = 0
)

// Chain 描述一根两骨链：肩关节 root，上臂长 R1、前臂长 R2，
// Pole 是固定参考方向（pole vector），Ref 是肘部朝向的固定参考方向。
type Chain struct {
	Root   vec3.V
	R1, R2 float64
	Pole   vec3.V
	Ref    vec3.V
}

// DMin / DMax 返回可达距离区间 [|R1-R2|, R1+R2]。
func (c Chain) DMin() float64 { return math.Abs(c.R1 - c.R2) }
func (c Chain) DMax() float64 { return c.R1 + c.R2 }

// Frame 是某一时刻的 IK 结果。
type Frame struct {
	T         float64
	Target    vec3.V
	Dist      float64 // 目标到肩关节的真实距离
	DistEff   float64 // 钳制进可达区间后的实际求解距离
	Reachable bool
	Elbow     vec3.V  // 肘关节位置
	ElbowDir  vec3.V  // 肩关节指向肘关节的单位向量（肘部方向）
	ThetaDeg  float64 // 肘部方向与固定参考方向 Ref 的夹角，度
	Branch    int     // +1/-1，奇异点为 0
	Singular  bool    // 两解重合（h=0）
	Clamped   bool    // 目标不可达、距离被钳制
}

// epsSing 判定奇异（两解重合）的 h 容差。
const epsSing = 1e-12

// Solve 求一帧 IK。prev 为上一帧肘部位置（首帧传 nil），
// 用于连续性选支：非奇异时取离上一帧肘部更近的那个解析解。
func (c Chain) Solve(t float64, target vec3.V, prev *vec3.V) Frame {
	to := vec3.Sub(target, c.Root)
	d := vec3.Norm(to)
	dMin, dMax := c.DMin(), c.DMax()

	f := Frame{T: t, Target: target, Dist: d, Reachable: d >= dMin-1e-12 && d <= dMax+1e-12}
	dEff := d
	if dEff < dMin {
		dEff = dMin
		f.Clamped = true
	}
	if dEff > dMax {
		dEff = dMax
		f.Clamped = true
	}
	f.DistEff = dEff

	e1, ok := vec3.Normalize(to)
	if !ok {
		// 目标与肩关节重合：几何退化，本分析的轨迹不经过该点。
		return f
	}
	pole, ok := vec3.Normalize(c.Pole)
	if !ok {
		pole = vec3.V{Z: 1}
	}
	// 两骨弯曲平面 = span(e1, pole)，两个解析解关于目标轴 e1 对称，
	// 沿 e2 = normalize(pole - (pole·e1)e1) 的 ± 方向分开；
	// e3 = e1×e2 与该平面正交。
	e2raw := vec3.Sub(pole, vec3.Scale(e1, vec3.Dot(pole, e1)))
	e2, ok := vec3.Normalize(e2raw)
	if !ok {
		// 目标方向与 pole 平行：取任意正交轴保持右手基连续。
		e2 = orthoFallback(e1)
	}

	a := (c.R1*c.R1 - c.R2*c.R2 + dEff*dEff) / (2 * dEff)
	h2 := c.R1*c.R1 - a*a
	if h2 < 0 {
		h2 = 0
	}
	h := math.Sqrt(h2)
	base := vec3.Add(c.Root, vec3.Scale(e1, a))
	elbowPlus := vec3.Add(base, vec3.Scale(e2, h))
	elbowMinus := vec3.Add(base, vec3.Scale(e2, -h))

	f.Singular = h <= epsSing
	if f.Singular {
		f.Elbow = base
		f.Branch = BranchCoinc
	} else {
		if prev == nil || vec3.Norm(vec3.Sub(elbowPlus, *prev)) <= vec3.Norm(vec3.Sub(elbowMinus, *prev)) {
			f.Elbow = elbowPlus
		} else {
			f.Elbow = elbowMinus
		}
		// 固定系下的分支号：肘部方向在 pole 投影轴 e2 上的分量符号。
		// 该分量 = ±h/R1，两解只在 h=0（重合）处才能变号，见分析文档中的证明。
		dir, _ := vec3.Normalize(vec3.Sub(f.Elbow, c.Root))
		f.ElbowDir = dir
		switch s := vec3.Dot(dir, e2); {
		case s > 0:
			f.Branch = BranchPlus
		case s < 0:
			f.Branch = BranchMinus
		default:
			f.Branch = BranchCoinc
		}
	}
	if dir, ok := vec3.Normalize(vec3.Sub(f.Elbow, c.Root)); ok {
		f.ElbowDir = dir
		f.ThetaDeg = vec3.AngleDeg(dir, c.Ref)
	}
	return f
}

// orthoFallback 在目标方向与 pole 平行时给出一个与 a 正交的单位向量。
func orthoFallback(a vec3.V) vec3.V {
	axis := vec3.V{X: 1}
	if math.Abs(a.X) > 0.9 {
		axis = vec3.V{Y: 1}
	}
	o, _ := vec3.Normalize(vec3.Cross(a, axis))
	return o
}
