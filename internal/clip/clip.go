// Package clip 做关键帧采样。
package clip

import (
	"fmt"

	"goanim/internal/model"
	"goanim/internal/quat"
)

func ease(u float64) float64 {
	u2 := u * u
	return -2*u2*u + 3*u2
}

// Eval 按插值方式在 t 处求值。
func Eval(keys []model.Key, loop bool, t float64, interp string, bones int) (model.Pose, error) {
	if len(keys) == 1 {
		return keys[0].Pose, nil
	}
	last := keys[len(keys)-1].Time
	if loop && last > 0 {
		t = t - last*float64(int(t/last))
		if t < 0 {
			t += last
		}
	}
	if t <= keys[0].Time {
		return keys[0].Pose, nil
	}
	if t >= last {
		return keys[len(keys)-1].Pose, nil
	}
	i := 0
	for i+1 < len(keys) && keys[i+1].Time < t {
		i++
	}
	a, b := keys[i], keys[i+1]
	span := b.Time - a.Time
	if span <= 0 {
		return model.Pose{}, fmt.Errorf("%w: 关键帧时间非递增", model.ErrBadOption)
	}
	u := (t - a.Time) / span
	w := u
	if interp == "cubic" {
		w = ease(u)
	}
	out := model.NewPose(bones)
	for j := 0; j < bones; j++ {
		if interp == "step" {
			out.Rot[j] = a.Pose.Rot[j]
			copy(out.Pos[j][:], a.Pose.Pos[j][:])
			continue
		}
		out.Rot[j] = quat.Slerp(a.Pose.Rot[j], b.Pose.Rot[j], w)
		for k := 0; k < 3; k++ {
			pa, pb := a.Pose.Pos[j][k], b.Pose.Pos[j][k]
			out.Pos[j][k] = pa + (pb-pa)*w
		}
	}
	return out, nil
}
