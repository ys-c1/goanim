// rootmotion 验证共用的夹具：一套骨骼层级和两组合成动画。
package main

import (
	"math"

	"goanim/api"
	"goanim/internal/model"
	"goanim/internal/quat"
	"goanim/internal/skel"
)

// BuildSkeleton 建一条 5 关节层级：root(0) -> spine(1) -> arm(2)，root -> thigh(3) -> shin(4)。
func BuildSkeleton() skel.Skeleton {
	s, err := skel.New([]int{-1, 0, 1, 0, 3})
	if err != nil {
		panic(err)
	}
	return s
}

// 各关节的静止局部平移（局部坐标，子骨骼相对父骨骼）。
var restLocal = [][3]float64{
	{0, 1.0, 0},   // root：世界中的高度
	{0, 0.4, 0},   // spine 相对 root
	{0.25, 0.3, 0}, // arm 相对 spine
	{0, -0.5, 0},  // thigh 相对 root
	{0, -0.5, 0},  // shin 相对 thigh
}

func axisQ(axis byte, a float64) quat.Q {
	h := a * 0.5
	s, c := math.Sin(h), math.Cos(h)
	switch axis {
	case 'x':
		return quat.Q{W: c, X: s}
	case 'y':
		return quat.Q{W: c, Y: s}
	default:
		return quat.Q{W: c, Z: s}
	}
}

// 末帧各关节相对首帧的局部旋转角（弧度），让姿态在整段里真实变化。
var endSwing = []struct {
	axis  byte
	angle float64
}{
	{'y', 0},                 // root 不旋转，只平移
	{'y', 0.6},               // spine 绕 y 摆
	{'z', -0.4},              // arm 绕 z 摆
	{'x', 0.8},               // thigh 绕 x 摆
	{'x', -0.5},              // shin 绕 x 反向摆
}

// 末帧根骨骼的世界位移（每秒），两组动画方向轨迹不同。
// A：直线匀速；B：水平面内圆弧转向。
func rootVelocity(group byte, t float64) [3]float64 {
	const speed = 1.0
	switch group {
	case 'A':
		return [3]float64{speed * t, 0, 0}
	default:
		// 半径 r = speed/omega 的圆弧，参数积分得到弧长恰为 speed*t。
		const omega = 1.0
		r := speed / omega
		return [3]float64{r * math.Sin(omega * t), 0, r * (1 - math.Cos(omega*t))}
	}
}

// BuildClip 构造一组两关键帧动画，时长 T，末帧根位移由轨迹决定。
func BuildClip(group byte, T float64) api.Clip {
	const bones = 5
	first := model.NewPose(bones)
	last := model.NewPose(bones)
	for j := 0; j < bones; j++ {
		first.Pos[j] = restLocal[j]
		last.Pos[j] = restLocal[j]
		last.Rot[j] = axisQ(endSwing[j].axis, endSwing[j].angle)
	}
	d := rootVelocity(group, T)
	last.Pos[0] = [3]float64{
		restLocal[0][0] + d[0],
		restLocal[0][1],
		restLocal[0][2] + d[2],
	}
	return api.Clip{
		Loop:  false,
		Keys:  []model.Key{{Time: 0, Pose: first}, {Time: T, Pose: last}},
	}
}
