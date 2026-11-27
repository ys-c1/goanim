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

// 跑步剪辑首帧即参考帧；呼吸层与受击层以它为零点。
func runClip() Clip {
	a := NewPose(2)
	a.Rot[0] = quat.Q{W: 1, X: 0.1, Y: 0.05}.Normalize()
	a.Rot[1] = quat.Q{W: 1, Y: 0.12}.Normalize()
	b := NewPose(2)
	b.Rot[0] = quat.Q{W: 1, X: 0.3, Y: 0.1}.Normalize()
	b.Rot[1] = quat.Q{W: 1, Y: 0.25, Z: 0.05}.Normalize()
	return Clip{Loop: true, Keys: []Key{{Time: 0, Pose: a}, {Time: 1, Pose: b}}}
}

func breatheLayer() Clip {
	// 在首帧姿态上叠一个胸廓俯仰。
	p := NewPose(2)
	p.Rot[0] = quat.Q{W: 1, X: 0.1, Y: 0.05}.Normalize().Mul(quat.FromAxisAngle([3]float64{1, 0, 0}, 0.04))
	p.Rot[1] = quat.Q{W: 1, Y: 0.12}.Normalize()
	return Clip{Loop: true, Keys: []Key{{Time: 0, Pose: p}}}
}

func TestLayerZeroWeightMatchesSample(t *testing.T) {
	run := runClip()
	opt := DefaultOptions()
	ref, err := Sample(run, 0, opt)
	if err != nil {
		t.Fatal(err)
	}
	d, err := LayerDelta(ref, breatheLayer().Keys[0].Pose)
	if err != nil {
		t.Fatal(err)
	}
	for _, tt := range []float64{0, 0.25, 0.5, 0.9} {
		base, err := Sample(run, tt, opt)
		if err != nil {
			t.Fatal(err)
		}
		got, err := LayerApply(base, d, 0)
		if err != nil {
			t.Fatal(err)
		}
		for j := range base.Rot {
			if got.Rot[j] != base.Rot[j] {
				t.Errorf("t=%.2f bone=%d: w=0 旋转应与采样值逐分量相同", tt, j)
			}
			if got.Pos[j] != base.Pos[j] {
				t.Errorf("t=%.2f bone=%d: w=0 平移应与采样值逐分量相同", tt, j)
			}
		}
		dev := LayerDeviationDeg(got, base)
		for j, x := range dev {
			if x != 0 {
				t.Errorf("t=%.2f bone=%d: 偏差应为 0，实得 %v 度", tt, j, x)
			}
		}
	}
}
