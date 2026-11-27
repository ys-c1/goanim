// Package layer 把"参考帧 + 叠加层"施加到基础动画上。
//
// 记 r = 参考帧位姿，b = 基础动画位姿，ℓ = 叠加层位姿（与基础动画同空间的绝对位姿）。
// 骨骼四元数是相对父骨的局部旋转，"减去参考帧"取左乘其逆：
//
//	D      = r⁻¹ ⊗ ℓ                   // 层相对参考帧的偏移
//	posed  = b ⊗ D^w                   // 在骨骼局部空间叠加，D^w = exp(w·log D)
//	pos    = b.pos + w·(ℓ.pos − r.pos) // 平移按向量差加权
//
// "⊗ r⁻¹" 就是"减去参考帧"这一步。于是：
//   - ℓ = r 时 D = 单位元，叠加层不引入任何偏移；
//   - w = 0 时 D^0 = 单位元、平移加权为 0，posed 与 b 逐关节逐分量相同。
//
// 若漏掉 r⁻¹（直接写 D = ℓ，即 out = b ⊗ ℓ^w），参考帧姿态会随层再乘一次：
// 层回到参考帧的时刻，旋转变成 b ⊗ r^w，w=1 时相对 b 额外多乘一个 r，
// 即参考帧被计入两次，整段动画被整体带歪（b=r 时得到 r²）。
// 证明性用例见 layer_test.go，数值对照见 cmd/layerbench。
package layer

import (
	"fmt"
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// Delta 求叠加层相对参考帧的偏移：D[j] = ref[j]⁻¹ ⊗ layer[j]，平移取差。
//
// 这是"先减去参考帧再相加"在 SO(3) 上的正确写法：层回到参考帧时 D=单位元，
// 作用在骨骼局部空间（右乘），不会改写基础位姿自身的支点与父骨朝向。
func Delta(ref, lay model.Pose) (model.Pose, error) {
	if !sameShape(ref, lay) {
		return model.Pose{}, fmt.Errorf("%w: 骨骼数不一致", model.ErrBadOption)
	}
	d := model.NewPose(len(ref.Rot))
	for j := range ref.Rot {
		r := ref.Rot[j].Normalize()
		d.Rot[j] = r.Conj().Mul(lay.Rot[j].Normalize()).Normalize()
		d.Pos[j] = sub3(lay.Pos[j], ref.Pos[j])
	}
	return d, nil
}

// Apply 把偏移以权重 w 叠加到基础位姿上：out = base ⊗ D^w，平移 base + w·Δpos。
// w=0 时逐关节原样返回 base（不走 exp/log 与归一化，杜绝数值扰动）；
// w=1 时返回 base ⊗ D。w 超出 [0,1] 属参数错误。
func Apply(base, delta model.Pose, w float64) (model.Pose, error) {
	if w < 0 || w > 1 {
		return model.Pose{}, fmt.Errorf("%w: w=%v 不在 [0,1]", model.ErrBadWeight, w)
	}
	if !sameShape(base, delta) {
		return model.Pose{}, fmt.Errorf("%w: 骨骼数不一致", model.ErrBadOption)
	}
	out := model.NewPose(len(base.Rot))
	for j := range base.Rot {
		if w == 0 {
			out.Rot[j] = base.Rot[j]
		} else if w == 1 {
			out.Rot[j] = base.Rot[j].Mul(delta.Rot[j]).Normalize()
		} else {
			out.Rot[j] = base.Rot[j].Mul(quat.Pow(delta.Rot[j], w)).Normalize()
		}
		for k := 0; k < 3; k++ {
			out.Pos[j][k] = base.Pos[j][k] + w*delta.Pos[j][k]
		}
	}
	return out, nil
}

// ApplyMissedRef 是漏减参考帧的对照实现：把层位姿当成偏移直接叠，
// out = base ⊗ layer^w、out.pos = base.pos + w·layer.pos。
// 仅供测试与对照报告，生产代码不得调用。
func ApplyMissedRef(base, lay model.Pose, w float64) (model.Pose, error) {
	if w < 0 || w > 1 {
		return model.Pose{}, fmt.Errorf("%w: w=%v 不在 [0,1]", model.ErrBadWeight, w)
	}
	if !sameShape(base, lay) {
		return model.Pose{}, fmt.Errorf("%w: 骨骼数不一致", model.ErrBadOption)
	}
	out := model.NewPose(len(base.Rot))
	for j := range base.Rot {
		if w == 0 {
			out.Rot[j] = base.Rot[j]
		} else {
			out.Rot[j] = base.Rot[j].Mul(quat.Pow(lay.Rot[j].Normalize(), w)).Normalize()
		}
		for k := 0; k < 3; k++ {
			out.Pos[j][k] = base.Pos[j][k] + w*lay.Pos[j][k]
		}
	}
	return out, nil
}

// Inverse 位姿逆：旋转取共轭、平移取反，供调用方复核 D = ref⁻¹ ⊗ layer。
func Inverse(p model.Pose) model.Pose {
	out := model.NewPose(len(p.Rot))
	for j := range p.Rot {
		out.Rot[j] = p.Rot[j].Normalize().Conj()
		for k := 0; k < 3; k++ {
			out.Pos[j][k] = -p.Pos[j][k]
		}
	}
	return out
}

// DeviationDeg 逐关节姿态夹角，单位度（quat.Angle 取短弧）。
func DeviationDeg(actual, ref model.Pose) []float64 {
	n := len(ref.Rot)
	if len(actual.Rot) < n {
		n = len(actual.Rot)
	}
	out := make([]float64, n)
	for j := 0; j < n; j++ {
		out[j] = math.Abs(quat.Angle(actual.Rot[j], ref.Rot[j])) * 180 / math.Pi
	}
	return out
}

func sameShape(a, b model.Pose) bool {
	return len(a.Rot) == len(b.Rot) && len(a.Pos) == len(b.Pos)
}

func sub3(a, b [3]float64) [3]float64 { return [3]float64{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
