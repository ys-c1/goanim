package main

import (
	"math"
	"testing"

	"goanim/internal/quat"
)

// 固化内核 quat.Angle 的 2 倍系数 bug：教科书 60° 旋转四元数，
// 内核只量出 30°。本分析的角速度口径必须规避它，否则所有速度都会减半。
func TestKernelAngleHalfBug(t *testing.T) {
	q := quat.Q{W: math.Cos(math.Pi / 6), X: math.Sin(math.Pi / 6)} // 绕 X 60°
	got := quat.Angle(q, quat.Identity()) * 180 / math.Pi
	if math.Abs(got-30) > 1e-9 {
		t.Fatalf("内核 bug 表现已变化，got=%g", got)
	}
	if g := angDeg(q, quat.Identity()); math.Abs(g-60) > 1e-9 {
		t.Fatalf("本分析的 angDeg 应给出正确全角 60°，got=%g", g)
	}
}

// 容差：8 次四元数连乘的舍入残差在 1e-6 度量级，角度速度差按 1e-9 度/秒判零。
const (
	epsPose = 1e-5
	epsVel  = 1e-9
)

// 校验构造前提：总转角闭合，接缝帧与首帧姿态严格重合（位置连续）。
func TestClosure(t *testing.T) {
	for _, c := range clips() {
		sum := 0.0
		for _, s := range c.step {
			sum += s
		}
		if math.Mod(math.Abs(sum), 360) > 1e-9 {
			t.Fatalf("%s 总转角 %g 不是 360 的整数倍，无法首尾重合", c.name, sum)
		}
		q := build(c)
		if g := angDeg(q[len(q)-1], q[0]); g > epsPose {
			t.Fatalf("%s 接缝位置差 %g 度，位置不连续", c.name, g)
		}
	}
}

// 关键结论：位置连续（位置差为零）时，接缝角速度差仍非零。
func TestPositionContinuousButVelocityNot(t *testing.T) {
	for _, c := range clips() {
		r := analyze(c)
		if r.posGap > epsPose {
			t.Fatalf("%s 位置不连续", c.name)
		}
		if math.Abs(r.jumpBefore) <= epsVel {
			t.Fatalf("%s 调整前接缝角速度差为零，无法演示问题", c.name)
		}
	}
}

// 反解校验：δω·dt 恰好等于首末区间夹角之差。
func TestInverseSolution(t *testing.T) {
	for _, c := range clips() {
		r := analyze(c)
		want := r.headAng0 - r.tailAng1
		if got := r.deltaOmega * r.dt; math.Abs(got-want) > 1e-9 {
			t.Fatalf("%s δω·dt=%g 与 θ+-θ-=%g 不符", c.name, got, want)
		}
		if math.Abs(r.bound-math.Abs(want)) > 1e-9 {
			t.Fatalf("%s 影响界应为 |θ+-θ-|", c.name)
		}
	}
}

// 核心验收：调整后两组动画的接缝角速度差必须为零，且接缝帧姿态不变。
func TestSeamVelocityGapBecomesZero(t *testing.T) {
	for _, c := range clips() {
		r := analyze(c)
		if math.Abs(r.jumpAfter) > epsVel {
			t.Fatalf("%s 调整后接缝角速度差 %g 度/秒，未归零", c.name, r.jumpAfter)
		}
		if r.seamFrameGap > epsPose {
			t.Fatalf("%s 接缝帧被改动 %g 度，破坏位置连续性", c.name, r.seamFrameGap)
		}
		if math.Abs(r.movedKeyGap-r.bound) > epsPose {
			t.Fatalf("%s 实际关键帧偏移未达到影响界", c.name)
		}
	}
}
