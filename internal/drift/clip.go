package drift

import (
	"math"

	"goanim/internal/clip"
	"goanim/internal/model"
	"goanim/internal/quat"
)

// 实验段完全确定，便于任何人复算：
//
//	6 个关键帧，时间 0…5 秒；8 根骨骼，每根绕固定轴、角度随关键帧变化；
//	用仓库自己的 clip.Eval（linear → quat.Slerp）在 [0,5] 上等距采 128 帧。
//
// 这样“压缩前的位姿”就是真实采样器的输出，而不是另写一套模型。
const (
	Frames = 128
	Bones  = 8
	keyN   = 6
)

// BuildClip 生成参考动画段，返回 [帧][骨骼] 的单位四元数。
func BuildClip() [][]quat.Q {
	keys := make([]model.Key, keyN)
	for k := 0; k < keyN; k++ {
		p := model.NewPose(Bones)
		for b := 0; b < Bones; b++ {
			amp := 0.45 + 0.09*float64(b)
			ang := amp * math.Sin(0.9*float64(k)+0.7*float64(b))
			p.Rot[b] = fromAxisAngle(axis(b), ang)
		}
		keys[k] = model.Key{Time: float64(k), Pose: p}
	}

	out := make([][]quat.Q, Frames)
	for f := 0; f < Frames; f++ {
		t := 5 * float64(f) / float64(Frames-1)
		pose, err := clip.Eval(keys, false, t, "linear", Bones)
		if err != nil {
			panic(err) // 固定输入，不应发生
		}
		frame := make([]quat.Q, Bones)
		copy(frame, pose.Rot)
		out[f] = frame
	}
	return out
}

func axis(b int) [3]float64 {
	x := math.Cos(math.Pi * float64(b) / 4)
	y := math.Sin(math.Pi * float64(b) / 4)
	z := 0.25 * (float64(b) - 3.5)
	n := math.Sqrt(x*x + y*y + z*z)
	return [3]float64{x / n, y / n, z / n}
}

func fromAxisAngle(ax [3]float64, ang float64) quat.Q {
	s := math.Sin(ang / 2)
	return quat.Q{W: math.Cos(ang / 2), X: ax[0] * s, Y: ax[1] * s, Z: ax[2] * s}
}

// AttitudeAngle 返回两个姿态之间的旋转角（弧度），取短弧：
//
//	θ = 2·acos(|a·b|)
//
// 注意：仓库里的 quat.Angle 返回的是 2·atan2(|a-b|,|a+b|)=acos(a·b)，
// 即“两个四元数作为 4 维向量的夹角”，恰好是姿态旋转角的一半。
// 监视告警里的“姿态夹角”应为旋转角，故漂移一律用本函数，避免少报一倍。
func AttitudeAngle(a, b quat.Q) float64 {
	d := math.Abs(a.Dot(b))
	if d > 1 {
		d = 1
	}
	return 2 * math.Acos(d)
}
