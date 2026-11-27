// 循环接缝角速度分析。
//
// 证明：首尾姿态重合只保证接缝处位置（姿态）连续，不保证角速度连续；
// 反解末帧角速度修正量使两侧角速度相等，并给出修正对姿态的影响界。
// 角速度口径：相邻采样点取短弧夹角（几何正确的全角，度）除以时间步，
// 换算成度每秒。接缝处取首、末各三个采样点。
//
// 内核 quat.Angle 的系数 bug（返回值恒为真值的一半）在 angDeg 处规避，
// 由 TestKernelAngleHalfBug 固化，详见 angDeg 注释。
package main

import (
	"fmt"
	"math"
	"os"

	"goanim/internal/quat"
)

// clip 是一段构造出来的循环动画：单轴旋转，step 为各区间有向转角（度），
// 总和为 360 的整数倍，因此末帧姿态与首帧严格重合。
type clip struct {
	name string
	axis [3]float64
	dt   float64
	step []float64
}

func clips() []clip {
	return []clip{
		{
			name: "动画A（10fps，绕X轴，8区间9采样点）",
			axis: [3]float64{1, 0, 0},
			dt:   0.1,
			step: []float64{60, 30, 45, 40, 50, 55, 50, 30}, // 和=360
		},
		{
			name: "动画B（20fps，绕Y轴，8区间9采样点）",
			axis: [3]float64{0, 1, 0},
			dt:   0.05,
			step: []float64{40, 50, 55, 50, 45, 50, 55, 15}, // 和=360
		},
	}
}

func axisAngle(axis [3]float64, deg float64) quat.Q {
	h := deg * math.Pi / 360 // 半角（弧度）
	s := math.Sin(h)
	return quat.Q{W: math.Cos(h), X: axis[0] * s, Y: axis[1] * s, Z: axis[2] * s}
}

// mul 四元数乘法，内核未导出，分析程序自备。
func mul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}

// angDeg 返回两个单位四元数的短弧夹角（度）。
//
// 注意：本仓库 quat.Angle 的恒等式系数有误——对单位四元数，短弧全角应为
// 2·acos(|dot|)（|dot| 选短弧）；内核用 2·atan2(|a-b|,|a+b|)，其 atan2
// 项本身等于半角，乘 2 后只还原出真值的一半（且不保证短弧）。此处按点积
// 自行计算正确全角，保证角速度是题目要求的物理度/秒口径。
func angDeg(a, b quat.Q) float64 {
	d := math.Abs(a.Dot(b))
	if d > 1 {
		d = 1
	}
	return 2 * math.Acos(d) * 180 / math.Pi
}

// build 累积生成采样点，末帧应回到单位姿态。
func build(c clip) []quat.Q {
	q := make([]quat.Q, len(c.step)+1)
	q[0] = quat.Identity()
	for i, s := range c.step {
		q[i+1] = mul(q[i], axisAngle(c.axis, s))
	}
	return q
}

type result struct {
	frames int
	dt     float64

	// 接缝两侧的区间角（度）与角速度（度每秒）。
	tailAng0, tailAng1 float64 // 末三点 f6-f7, f7-f8（f8 即接缝帧）
	headAng0, headAng1 float64 // 首三点 f0-f1, f1-f2（f0 与 f8 重合）
	omegaMinus         float64 // 接缝左侧（末区间）角速度
	omegaPlus          float64 // 接缝右侧（首区间）角速度

	posGap     float64 // 接缝处两侧姿态差（度），位置连续性证据
	jumpBefore float64 // 调整前接缝角速度差（度每秒）

	deltaOmega float64 // 反解：末帧需要调整的角速度量（度每秒）
	deltaTheta float64 // 等价的末区间角位移修正（度）
	bound      float64 // 调整对姿态的影响界（度）

	movedKeyGap  float64 // 实际被改动的关键帧姿态变化量（度）
	seamFrameGap float64 // 接缝帧自身姿态变化量（度）
	jumpAfter    float64 // 调整后接缝角速度差（度每秒）
}

func analyze(c clip) result {
	q := build(c)
	n := len(q) - 1 // 末帧下标，q[n] 与 q[0] 是接缝处同一姿态
	r := result{frames: len(q), dt: c.dt}

	r.tailAng0 = angDeg(q[n-2], q[n-1])
	r.tailAng1 = angDeg(q[n-1], q[n])
	r.headAng0 = angDeg(q[0], q[1])
	r.headAng1 = angDeg(q[1], q[2])

	r.omegaMinus = r.tailAng1 / c.dt
	r.omegaPlus = r.headAng0 / c.dt
	r.posGap = angDeg(q[n], q[0])
	r.jumpBefore = r.omegaMinus - r.omegaPlus

	// 反解：要求 omegaMinus' = omegaPlus。
	//   deltaOmega * dt = theta+ - theta-  => 末区间需补的角位移 deltaTheta。
	r.deltaOmega = r.omegaPlus - r.omegaMinus
	r.deltaTheta = r.deltaOmega * c.dt

	// 影响界：保持接缝帧 q[n]=q[0] 不动，把 q[n-1] 沿轴反向旋转 deltaTheta，
	// 则末区间夹角变为 theta+，两侧速度相等。任一关键帧的最大姿态偏移即 |deltaTheta|。
	r.bound = math.Abs(r.deltaTheta)

	qAdj := append([]quat.Q(nil), q...)
	qAdj[n-1] = mul(axisAngle(c.axis, -r.deltaTheta), q[n-1])

	r.movedKeyGap = angDeg(q[n-1], qAdj[n-1])
	r.seamFrameGap = angDeg(q[n], qAdj[n])
	omegaMinusAdj := angDeg(qAdj[n-1], qAdj[n]) / c.dt
	omegaPlusAdj := angDeg(qAdj[n], qAdj[1]) / c.dt
	r.jumpAfter = omegaMinusAdj - omegaPlusAdj
	return r
}

func main() {
	fail := false
	for _, c := range clips() {
		r := analyze(c)
		fmt.Printf("## %s\n", c.name)
		fmt.Printf("时间步 dt=%.3g s，采样点 %d 个，接缝帧 f%d 与 f0 为同一姿态\n\n", r.dt, r.frames, r.frames-1)

		fmt.Println("| 区间 | 相邻点夹角(度) | 角速度(度/秒) |")
		fmt.Println("|---|---:|---:|")
		fmt.Printf("| 末三点 f6→f7 | %.6g | %.6g |\n", r.tailAng0, r.tailAng0/r.dt)
		fmt.Printf("| 末三点 f7→f8（接缝左侧） | %.6g | %.6g |\n", r.tailAng1, r.omegaMinus)
		fmt.Printf("| 首三点 f0→f1（接缝右侧） | %.6g | %.6g |\n", r.headAng0, r.omegaPlus)
		fmt.Printf("| 首三点 f1→f2 | %.6g | %.6g |\n\n", r.headAng1, r.headAng1/r.dt)

		fmt.Printf("接缝位置差  |q(f8)-q(f0)| = %.3g 度（位置连续）\n", r.posGap)
		fmt.Printf("接缝角速度差(调整前) = %.6g 度/秒（速度不连续）\n\n", r.jumpBefore)

		fmt.Printf("反解末帧角速度修正量 δω = ω+ − ω- = %.6g 度/秒\n", r.deltaOmega)
		fmt.Printf("等价末区间角位移修正 δθ = δω·dt = %.6g 度\n", r.deltaTheta)
		fmt.Printf("姿态影响界 B = |δθ| = %.6g 度\n\n", r.bound)

		fmt.Printf("校验：被改动关键帧 f%d 实际偏移 = %.6g 度，接缝帧偏移 = %.3g 度\n", r.frames-2, r.movedKeyGap, r.seamFrameGap)
		fmt.Printf("校验：调整后接缝角速度差 = %.3g 度/秒（浮点舍入残差，断言阈值 1e-9）\n\n", r.jumpAfter)

		if math.Abs(r.jumpAfter) > 1e-9 || math.Abs(r.posGap) > 1e-5 ||
			math.Abs(r.movedKeyGap-r.bound) > 1e-5 || math.Abs(r.seamFrameGap) > 1e-5 {
			fail = true
		}
	}
	if fail {
		fmt.Fprintln(os.Stderr, "ASSERT FAILED")
		os.Exit(1)
	}
	fmt.Println("ALL ASSERTIONS PASSED: 调整后接缝角速度差为零，位置连续性保持。")
}
