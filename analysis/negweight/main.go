// 负权重分析程序（分析脚本，与 artifacts/ 中的不可信数据隔离）。
//
// 用仓库自身的 quat 原语：
//   - mixUnclamped：按 blend.Mix 的逐路 Slerp 累积顺序，但不做 t 截断（真实外推数学）
//   - blend.Mix：仓库实际发货内核（t<=0/t>=1 截断）
//   - 修正：负值截 0 后按正权重和重归一，再走发货内核
package main

import (
	"fmt"
	"math"
	"os"

	"goanim/api"
	"goanim/internal/blend"
	"goanim/internal/model"
	"goanim/internal/quat"
)

const bones = 4

// 各路绕 +X 轴的旋转角（弧度）；共同转轴保证符号判定无歧义。
var routeAng = map[int][]float64{
	2: {0.30, 0.80},
	3: {0.30, 0.80, 1.20},
}

// 帧：帧号、权重（和均为 1，允许出现一路负权重）。
type frame struct {
	id string
	w  []float64
}

var frames = map[int][]frame{
	2: {
		{"R2-F1", []float64{1.30, -0.30}},
		{"R2-F2", []float64{1.60, -0.60}},
		{"R2-F3", []float64{0.85, 0.15}},
	},
	3: {
		{"R3-F1", []float64{1.20, -0.35, 0.15}},
		{"R3-F2", []float64{-0.45, 0.90, 0.55}},
		{"R3-F3", []float64{1.05, -0.55, 0.50}},
		{"R3-F4", []float64{0.60, 0.25, 0.15}},
	},
}

// 每根骨骼在各路的缩放系数 c[j][i]，blend 角 = Σ_i w_i * c[j][i] * θ_i。
// 全部非负：各路姿态都位于参考姿态（rest）的同一侧，保证修正（凸组合）后不可能反向。
var c = [bones][]float64{
	{1.0, 0.7, 1.0},
	{0.25, 1.0, 0.6},
	{0.6, 0.4, 0.8},
	{0.9, 0.5, 0.4},
}

func rotX(theta float64) quat.Q {
	h := theta / 2
	return quat.Q{W: math.Cos(h), X: math.Sin(h)}
}

func buildPoses(r int) []model.Pose {
	ps := make([]model.Pose, r)
	for i := 0; i < r; i++ {
		ps[i] = model.NewPose(bones)
		for j := 0; j < bones; j++ {
			ps[i].Rot[j] = rotX(c[j][i] * routeAng[r][i])
		}
	}
	return ps
}

// slerpExt：与 quat.Slerp 同式，但不截断 t，允许外推。
func slerpExt(a, b quat.Q, t float64) quat.Q {
	d := a.Dot(b)
	if d < 0 {
		b = b.Neg()
		d = -d
	}
	if d > 0.9995 {
		return quat.Q{
			W: a.W + (b.W-a.W)*t,
			X: a.X + (b.X-a.X)*t,
			Y: a.Y + (b.Y-a.Y)*t,
			Z: a.Z + (b.Z-a.Z)*t,
		}.Normalize()
	}
	theta := math.Acos(d)
	s := math.Sin(theta)
	return quat.Q{
		W: (a.W*math.Sin((1-t)*theta) + b.W*math.Sin(t*theta)) / s,
		X: (a.X*math.Sin((1-t)*theta) + b.X*math.Sin(t*theta)) / s,
		Y: (a.Y*math.Sin((1-t)*theta) + b.Y*math.Sin(t*theta)) / s,
		Z: (a.Z*math.Sin((1-t)*theta) + b.Z*math.Sin(t*theta)) / s,
	}.Normalize()
}

// mixUnclamped：完全复刻 blend.Mix 的累积顺序，仅去掉 t 截断。
func mixUnclamped(poses []model.Pose, w []float64) model.Pose {
	out := model.NewPose(bones)
	for j := 0; j < bones; j++ {
		acc := poses[0].Rot[j]
		used := w[0]
		for i := 1; i < len(poses); i++ {
			if w[i] == 0 {
				continue
			}
			t := w[i] / (used + w[i])
			acc = slerpExt(acc, poses[i].Rot[j], t)
			used += w[i]
		}
		out.Rot[j] = acc
	}
	return out
}

// signedAngleX：绕 +X 轴的有符号转角（度）。参考姿态为单位四元数（rest）。
func signedAngleX(q quat.Q) float64 {
	if q.W < 0 {
		q = q.Neg()
	}
	return 2 * math.Atan2(q.X, q.W) * 180 / math.Pi
}

// angleToRef：与参考姿态（单位四元数）的短弧夹角（度，恒非负）。
func angleToRef(q quat.Q) float64 {
	return quat.Angle(quat.Identity(), q) * 180 / math.Pi
}

func clampRenorm(w []float64) []float64 {
	cp := make([]float64, len(w))
	sum := 0.0
	for i, x := range w {
		if x > 0 {
			cp[i] = x
			sum += x
		}
	}
	for i := range cp {
		cp[i] /= sum
	}
	return cp
}

func main() {
	opt := api.DefaultOptions()
	type routeSummary struct {
		revBefore, revAfter int
		maxRevBefore        float64
		negFrames           []string
	}
	sums := map[int]*routeSummary{}
	for _, r := range []int{2, 3} {
		sums[r] = &routeSummary{}
		poses := buildPoses(r)
		fmt.Printf("================ R=%d 路 ================\n", r)
		fmt.Printf("各路绕+X轴转角(度):")
		for i := 0; i < r; i++ {
			fmt.Printf(" 路%d=%.2f", i, routeAng[r][i]*180/math.Pi)
		}
		fmt.Println()
		for _, f := range frames[r] {
			fmt.Printf("\n--- 帧 %s 权重 %v\n", f.id, f.w)
			negRoutes := []int{}
			for i, x := range f.w {
				if x < 0 {
					negRoutes = append(negRoutes, i)
				}
			}
			if len(negRoutes) > 0 {
				sums[r].negFrames = append(sums[r].negFrames, f.id)
				fmt.Printf("符号判定: 负权重出现在 ")
				for _, i := range negRoutes {
					fmt.Printf("路%d(w=%.2f) ", i, f.w[i])
				}
				fmt.Println()
			} else {
				fmt.Println("符号判定: 无负权重")
			}

			before := mixUnclamped(poses, f.w)

			w2 := clampRenorm(f.w)
			after, err := blend.Mix(poses, w2, opt.Epsilon)
			if err != nil {
				panic(err)
			}
			shipped, errShipped := blend.Mix(poses, f.w, opt.Epsilon)
			if errShipped != nil {
				panic(errShipped)
			}

			fmt.Println("joint | 修正前有符号角 | 修正后有符号角 | 反向? | 反向角(修正前) | 反向角(修正后) | 修正量Δ")
			nRev := 0
			maxRev := 0.0       // 仅在反向关节中取最大夹角
			maxRevAfter := 0.0
			for j := 0; j < bones; j++ {
				sb := signedAngleX(before.Rot[j])
				sa := signedAngleX(after.Rot[j])
				rev := sb < 0
				if rev {
					nRev++
				}
				rb := 0.0
				if rev {
					rb = angleToRef(before.Rot[j]) // 反向角仅对反向关节有定义
				}
				ra := 0.0 // 修正后无反向关节，反向角恒 0
				if rb > maxRev {
					maxRev = rb
				}
				if ra > maxRevAfter {
					maxRevAfter = ra
				}
				flag := ""
				if rev {
					flag = "是"
				}
				fmt.Printf("  J%d  | %+12.3f | %+12.3f | %4s | %12.3f | %12.3f | %+.3f\n",
					j, sb, sa, flag, rb, ra, sa-sb)
			}
			fmt.Printf("汇总[%s]: 反向关节数(修正前)=%d  修正后=0  最大反向角(前)=%.3f°  最大反向角(后)=0.000°  差值=%.3f°\n",
				f.id, nRev, maxRev, maxRev)
			sums[r].revBefore += nRev
			if maxRev > sums[r].maxRevBefore {
				sums[r].maxRevBefore = maxRev
			}

			// 发货内核（t 截断）实际输出，用于说明当前二进制行为。
			fmt.Print("发货内核 blend.Mix 同输入有符号角:")
			for j := 0; j < bones; j++ {
				fmt.Printf(" J%d=%+.3f", j, signedAngleX(shipped.Rot[j]))
			}
			fmt.Println()
		}
		fmt.Printf(">>> R=%d 全局: 含负权重帧=%v  反向关节-帧次 修正前=%d/修正后=%d  全局最大反向角 前=%.3f°/后=0.000°  差值=%.3f°\n\n",
			r, sums[r].negFrames, sums[r].revBefore, sums[r].revAfter, sums[r].maxRevBefore, sums[r].maxRevBefore)
	}

	// 数值断言：修正后反向关节数必须为零；且同轴下混合角等于 Σwθ（外推恒等式）。
	fail := false
	for _, r := range []int{2, 3} {
		poses := buildPoses(r)
		for _, f := range frames[r] {
			before := mixUnclamped(poses, f.w)
			for j := 0; j < bones; j++ {
				want := 0.0
				for i := 0; i < r; i++ {
					want += f.w[i] * c[j][i] * routeAng[r][i]
				}
				got := signedAngleX(before.Rot[j]) * math.Pi / 180
				if math.Abs(got-want) > 1e-6 {
					fmt.Printf("断言失败: R=%d %s J%d got=%.9f want=%.9f\n", r, f.id, j, got, want)
					fail = true
				}
			}
			after, _ := blend.Mix(poses, clampRenorm(f.w), opt.Epsilon)
			for j := 0; j < bones; j++ {
				if signedAngleX(after.Rot[j]) < -1e-12 {
					fmt.Printf("断言失败: 修正后仍反向 R=%d %s J%d\n", r, f.id, j)
					fail = true
				}
			}
		}
	}
	if fail {
		os.Exit(1)
	}
	fmt.Println("断言通过: 外推恒等式 Σwθ 数值吻合；全部修正帧反向关节数为 0")
}
