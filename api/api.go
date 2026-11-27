// Package api 是 goanim 的对外入口，提供采样、混合与 IK。
package api

import (
	"fmt"

	"goanim/internal/blend"
	"goanim/internal/clip"
	"goanim/internal/ik"
	"goanim/internal/layer"
	"goanim/internal/model"
)

// 类型与错误的对外别名。
type (
	Pose = model.Pose
	Key  = model.Key
	Clip = model.Clip
)

var (
	ErrBadOption = model.ErrBadOption
	ErrBadBone   = model.ErrBadBone
	ErrBadWeight = model.ErrBadWeight
)

// Options 是所有可调参数的唯一入口。
type Options struct {
	Bones   int     // 骨骼数，默认 4
	Interp  string  // 采样方式 step | linear | cubic，默认 linear
	Epsilon float64 // 权重归一容差，默认 1e-6
}

// DefaultOptions 返回默认参数。
func DefaultOptions() Options {
	return Options{Bones: 4, Interp: "linear", Epsilon: 1e-6}
}

func (o Options) validate() error {
	if o.Bones <= 0 || o.Bones > 64 {
		return fmt.Errorf("%w: Bones=%d", ErrBadOption, o.Bones)
	}
	switch o.Interp {
	case "step", "linear", "cubic":
	default:
		return fmt.Errorf("%w: Interp=%q", ErrBadOption, o.Interp)
	}
	if o.Epsilon <= 0 || o.Epsilon > 1e-2 {
		return fmt.Errorf("%w: Epsilon=%v", ErrBadOption, o.Epsilon)
	}
	return nil
}

// NewPose 建一个零位姿。
func NewPose(n int) Pose { return model.NewPose(n) }

// Sample 在时刻 t 采样。
func Sample(c Clip, t float64, opt Options) (Pose, error) {
	if err := opt.validate(); err != nil {
		return Pose{}, err
	}
	if len(c.Keys) == 0 {
		return Pose{}, fmt.Errorf("%w: 无关键帧", ErrBadOption)
	}
	return clip.Eval(c.Keys, c.Loop, t, opt.Interp, len(c.Keys[0].Pose.Rot))
}

// Blend 按权重混合多个位姿。
func Blend(poses []Pose, weights []float64, opt Options) (Pose, error) {
	if err := opt.validate(); err != nil {
		return Pose{}, err
	}
	if len(poses) == 0 || len(poses) != len(weights) {
		return Pose{}, fmt.Errorf("%w: poses=%d weights=%d", ErrBadOption, len(poses), len(weights))
	}
	return blend.Mix(poses, weights, opt.Epsilon)
}

// IKSolve 用解析法求两骨 IK，返回肘关节内角。
func IKSolve(upper, lower, target float64) (float64, error) {
	return ik.TwoBone(upper, lower, target)
}

// LayerDelta 求叠加层相对参考帧的偏移，D = ref⁻¹ ⊗ layer。
func LayerDelta(ref, lay Pose) (Pose, error) { return layer.Delta(ref, lay) }

// LayerApply 把偏移以权重 w 叠加到基础位姿上，out = base ⊗ D^w。
func LayerApply(base, delta Pose, w float64) (Pose, error) { return layer.Apply(base, delta, w) }

// LayerDeviationDeg 逐关节姿态夹角，单位度。
func LayerDeviationDeg(actual, ref Pose) []float64 { return layer.DeviationDeg(actual, ref) }
