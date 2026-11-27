// Package blend 做位姿加权混合。
package blend

import (
	"fmt"
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// Mix 权重和为一时返回归一化混合位姿，否则报错。
func Mix(poses []model.Pose, w []float64, eps float64) (model.Pose, error) {
	sum := 0.0
	for _, x := range w {
		sum += x
	}
	if math.Abs(sum-1) > eps {
		return model.Pose{}, fmt.Errorf("%w: sum=%v", model.ErrBadWeight, sum)
	}
	bones := len(poses[0].Rot)
	for _, p := range poses {
		if len(p.Rot) != bones {
			return model.Pose{}, fmt.Errorf("%w: 骨骼数不一致", model.ErrBadOption)
		}
	}
	out := model.NewPose(bones)
	for j := 0; j < bones; j++ {
		acc := poses[0].Rot[j]
		used := w[0]
		for i := 1; i < len(poses); i++ {
			if w[i] == 0 {
				continue
			}
			t := w[i] / (used + w[i])
			acc = quat.Slerp(acc, poses[i].Rot[j], t)
			used += w[i]
		}
		out.Rot[j] = acc
		for k := 0; k < 3; k++ {
			s := 0.0
			for i := range poses {
				s += poses[i].Pos[j][k] * w[i]
			}
			out.Pos[j][k] = s
		}
	}
	return out, nil
}
