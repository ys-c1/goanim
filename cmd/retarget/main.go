// Package main 验证重定向到不同骨长骨架时的末端位置误差：
// 未补偿时误差 E = |s-1|·D(θ)，按长度比 s 缩放局部平移后误差归零。
package main

import (
	"fmt"
	"math"
	"os"

	"goanim/api"
	"goanim/internal/quat"
)

// 容差：末端位置误差上限（骨架总长约 1.15，取 1e-3 即毫米级）。
const tol = 1e-3

// 源骨架四段链（腿）：髋→膝→踝→趾尖，局部平移沿 -Y。
var offsets = [][3]float64{
	{0, -0.45, 0}, // 大腿
	{0, -0.45, 0}, // 小腿
	{0, -0.15, 0}, // 足
	{0, -0.10, 0}, // 趾
}

func mul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}

// rot 用单位四元数旋转向量：v' = 2(u·v)u + (w²-u·u)v + 2w(u×v)。
func rot(q quat.Q, v [3]float64) [3]float64 {
	u := [3]float64{q.X, q.Y, q.Z}
	dot := u[0]*v[0] + u[1]*v[1] + u[2]*v[2]
	cross := [3]float64{
		u[1]*v[2] - u[2]*v[1],
		u[2]*v[0] - u[0]*v[2],
		u[0]*v[1] - u[1]*v[0],
	}
	k := q.W*q.W - u[0]*u[0] - u[1]*u[1] - u[2]*u[2]
	return [3]float64{
		2*dot*u[0] + k*v[0] + 2*q.W*cross[0],
		2*dot*u[1] + k*v[1] + 2*q.W*cross[1],
		2*dot*u[2] + k*v[2] + 2*q.W*cross[2],
	}
}

// fk 前向运动学：p = Σ_i (q_0⊗…⊗q_i)·t_i。
func fk(rots []quat.Q, offs [][3]float64) [3]float64 {
	rw := quat.Identity()
	var p [3]float64
	for i := range rots {
		rw = mul(rw, rots[i]).Normalize()
		o := rot(rw, offs[i])
		p[0] += o[0]
		p[1] += o[1]
		p[2] += o[2]
	}
	return p
}

func dist(a, b [3]float64) float64 {
	dx, dy, dz := a[0]-b[0], a[1]-b[1], a[2]-b[2]
	return math.Sqrt(dx*dx + dy*dy + dz*dz)
}

func norm(v [3]float64) float64 { return math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) }

func scaled(offs [][3]float64, s float64) [][3]float64 {
	out := make([][3]float64, len(offs))
	for i, o := range offs {
		out[i] = [3]float64{s * o[0], s * o[1], s * o[2]}
	}
	return out
}

// compensated 补偿量 Δt_i = (s-1)·t_i，即 t̃_i = t_i + Δt_i = s·t_i。
func compensated(offs [][3]float64, s float64) [][3]float64 {
	out := make([][3]float64, len(offs))
	for i, o := range offs {
		out[i] = [3]float64{o[0] + (s-1)*o[0], o[1] + (s-1)*o[1], o[2] + (s-1)*o[2]}
	}
	return out
}

func axisAngle(deg float64) quat.Q {
	h := deg * math.Pi / 360 // 绕 X 轴，半角
	return quat.Q{W: math.Cos(h), X: math.Sin(h)}.Normalize()
}

// walkClip 源骨架上的两关键帧动画：站立到屈膝，旋转绕 X 轴。
func walkClip() api.Clip {
	mk := func(angles []float64) api.Pose {
		p := api.NewPose(len(offsets))
		for i := range p.Rot {
			p.Rot[i] = axisAngle(angles[i])
			p.Pos[i] = offsets[i]
		}
		return p
	}
	return api.Clip{Keys: []api.Key{
		{Time: 0, Pose: mk([]float64{-20, 30, -10, 5})},
		{Time: 1, Pose: mk([]float64{-45, 70, -15, 10})},
	}}
}

func main() {
	opt := api.DefaultOptions()
	opt.Bones = len(offsets)
	c := walkClip()
	ratios := []float64{1.5, 2.0}
	frames := []float64{0, 0.25, 0.5, 0.75, 1.0}

	fmt.Printf("容差 tol = %.0e，长度比 s ∈ {1.5, 2.0}，误差为欧氏距离\n", tol)
	fmt.Printf("%-6s %-4s %10s %12s %12s %12s  %s\n",
		"t", "s", "D(θ)", "E_理论", "E_补偿前", "E_补偿后", "判定")

	maxBefore := map[float64]float64{}
	var maxAfter float64
	for _, f := range frames {
		pose, err := api.Sample(c, f, opt)
		if err != nil {
			fmt.Fprintln(os.Stderr, "sample failed:", err)
			os.Exit(1)
		}
		naive := fk(pose.Rot, pose.Pos) // 旋转照搬、平移不缩放
		d := norm(naive)                // D(θ)：根到末端的距离
		for _, s := range ratios {
			desired := fk(pose.Rot, scaled(pose.Pos, s))   // 目标骨架上的期望末端
			comp := fk(pose.Rot, compensated(pose.Pos, s)) // 平移按 s 缩放后
			eBefore := dist(naive, desired)
			eAfter := dist(comp, desired)
			verdict := "补偿前超差"
			if eBefore <= tol {
				verdict = "补偿前通过"
			}
			if eAfter > tol {
				verdict += "，补偿后仍超差!"
			} else {
				verdict += "，补偿后通过"
			}
			fmt.Printf("%-6.2f %-4.1f %10.6f %12.6e %12.6e %12.6e  %s\n",
				f, s, d, (s-1)*d, eBefore, eAfter, verdict)
			if eBefore > maxBefore[s] {
				maxBefore[s] = eBefore
			}
			if eAfter > maxAfter {
				maxAfter = eAfter
			}
		}
	}
	fmt.Printf("\n线性验证: maxE(s=2.0)/maxE(s=1.5) = %.6f（理论值 (2-1)/(1.5-1) = 2）\n",
		maxBefore[2.0]/maxBefore[1.5])
	fmt.Printf("补偿后最大误差 = %.3e（s=1.5、2.0 均可精确表示，t+(s-1)t 与 s·t 逐位相等，残差为 0）\n", maxAfter)
}
