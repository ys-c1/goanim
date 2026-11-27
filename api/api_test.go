package api

import (
	"math"
	"testing"

	"goanim/internal/quat"
)

func twoKey() Clip {
	a := NewPose(1)
	b := NewPose(1)
	b.Rot[0] = quat.Q{W: 1, X: 0.3}.Normalize()
	return Clip{Loop: true, Keys: []Key{{Time: 0, Pose: a}, {Time: 1, Pose: b}}}
}

func TestSampleEndpoints(t *testing.T) {
	c := twoKey()
	opt := DefaultOptions()
	p0, err := Sample(c, 0, opt)
	if err != nil {
		t.Fatal(err)
	}
	if math.Abs(p0.Rot[0].W-1) > 1e-9 {
		t.Fatal("零时刻应为单位四元数")
	}
	nc := c
	nc.Loop = false
	p1, _ := Sample(nc, 1, opt)
	if quat.Angle(p1.Rot[0], nc.Keys[1].Pose.Rot[0]) > 1e-9 {
		t.Fatal("非循环时末时刻应等于末关键帧")
	}
	pl, _ := Sample(c, 1, opt)
	if quat.Angle(pl.Rot[0], c.Keys[0].Pose.Rot[0]) > 1e-9 {
		t.Fatal("循环时整周期应回到起点")
	}
}

func TestLoopWraps(t *testing.T) {
	c := twoKey()
	opt := DefaultOptions()
	a, _ := Sample(c, 0.25, opt)
	b, _ := Sample(c, 1.25, opt)
	if quat.Angle(a.Rot[0], b.Rot[0]) > 1e-9 {
		t.Fatal("循环采样未按周期回绕")
	}
}

func TestBlendRejectsUnnormalized(t *testing.T) {
	p := NewPose(1)
	if _, err := Blend([]Pose{p, p}, []float64{0.5, 0.7}, DefaultOptions()); err == nil {
		t.Fatal("权重和不为理应报错")
	}
	if _, err := Blend([]Pose{p, p}, []float64{0.5, 0.5}, DefaultOptions()); err != nil {
		t.Fatalf("归一权重应通过: %v", err)
	}
}

func TestIKReach(t *testing.T) {
	if _, err := IKSolve(1, 1, 2.5); err == nil {
		t.Fatal("超出可达范围应报错")
	}
	if _, err := IKSolve(1, 1, 1); err != nil {
		t.Fatalf("可达范围应成功: %v", err)
	}
}
