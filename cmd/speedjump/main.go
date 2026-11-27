// speedjump 复现"切换播放速度后动作一卡一卡的"：
// 分段重参数化 v'(t) = r·v0 + a·(t-Tk) 在切换点的速度跳变。
// 跳变量按相邻两帧的角速度差计算，单位度每秒。
package main

import (
	"fmt"
	"math"

	"goanim/api"
	"goanim/internal/quat"
)

// physAngle 返回两个位姿四元数之间的物理转角（度）。
// quat.Angle 给的是四元数超球面夹角，物理转角是它的 2 倍。
func physAngle(a, b quat.Q) float64 {
	return 2 * quat.Angle(a, b) * 180 / math.Pi
}

func rotPose(n int, q quat.Q) api.Pose {
	p := api.NewPose(n)
	for i := range p.Rot {
		p.Rot[i] = q.Normalize()
	}
	return p
}

// 切换点 T（段长 L），速率 r 全程不变，加率 a 分段内为常数、段起点局部时间清零。
const (
	T    = 0.5 // 切换时刻（秒），即段长 L
	rate = 1.0 // 速率 r，取值区间 [0.5, 2.0]，实验取中点 1.0
)

// tau 段内重参数化后的片段时间：dτ/dt = (r·ω0 + a·s)/ω0，s 为段内局部时间。
// 即角速度 v'(t) = ω0·dτ/dt = r·ω0 + a·s，位置（相位）在切换点连续。
func tau(t, a, omega0 float64) float64 {
	if t <= T {
		return rate*t + a*t*t/(2*omega0)
	}
	tauT := rate*T + a*T*T/(2*omega0)
	s := t - T
	return tauT + rate*s + a*s*s/(2*omega0)
}

func main() {
	const bones = 1
	target := quat.Q{W: 1, X: 0.2, Y: 0.1, Z: 0.05}.Normalize()
	c := api.Clip{Loop: false, Keys: []api.Key{
		{Time: 0, Pose: api.NewPose(bones)},
		{Time: 1, Pose: rotPose(bones, target)},
	}}
	opt := api.DefaultOptions()
	opt.Bones = bones

	// 原片段角速度（linear slerp，匀速）：总转角 / 1 秒。
	omega0 := physAngle(api.NewPose(bones).Rot[0], target)
	fmt.Printf("原片段角速度 omega0 = %.4f deg/s（1 秒内匀速转过 %.4f 度）\n\n", omega0, omega0)

	for _, fps := range []float64{60, 6000} {
		dt := 1 / fps
		fmt.Printf("帧率 %.0f fps（dt = %.6f s），切换点 T = %.1f s，r = %.1f\n", fps, dt, T, rate)
		fmt.Printf("%-4s %-8s %-14s %-14s %-10s\n", "组", "a", "理论跳变 a·L", "实测跳变", "连续性")
		for _, a := range []float64{0, 1, 2} { // 加率取值区间 [0, 2]，取 0/1/2 三组
			// 采样切换点前后各两帧，按相邻两帧角速度差求跳变。
			sample := func(t float64) api.Pose {
				p, err := api.Sample(c, tau(t, a, omega0), opt)
				if err != nil {
					panic(err)
				}
				return p
			}
			p0 := sample(T - 2*dt).Rot[0]
			p1 := sample(T - dt).Rot[0]
			p2 := sample(T).Rot[0]
			p3 := sample(T + dt).Rot[0]
			wBefore := physAngle(p0, p1) / dt // 切换点前一对相邻帧的角速度
			wAfter := physAngle(p2, p3) / dt  // 切换点后一对相邻帧的角速度
			jump := wAfter - wBefore
			cont := "不连续"
			if a == 0 {
				cont = "连续"
			}
			fmt.Printf("%-4d %-8.1f %-14.4f %-14.4f %-10s\n", int(a)+1, a, a*T, jump, cont)
			if fps == 60 && a == 0 {
				fmt.Printf("     （a=0 时实测 %.2e，为浮点残差，理论上严格为 0）\n", jump)
			}
		}
		fmt.Println()
	}
}
