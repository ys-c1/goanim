package skel

import (
	"math"
	"testing"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// 三关节层级 root(0) -> a(1) -> b(2)，带子骨骼旋转，避免只测平移退化情形。
func testSkeleton(t *testing.T) Skeleton {
	s, err := New([]int{-1, 0, 1})
	if err != nil {
		t.Fatalf("建层级失败: %v", err)
	}
	return s
}

func testPose(rootPos [3]float64) model.Pose {
	p := model.NewPose(3)
	p.Pos[0] = rootPos
	p.Pos[1] = [3]float64{0, 1, 0}
	p.Pos[2] = [3]float64{0.5, 0.5, 0}
	// 子骨骼带非平凡旋转，验证旋转不被根运动抽取影响。
	p.Rot[1] = quat.Q{W: math.Cos(0.3), X: math.Sin(0.3)}
	p.Rot[2] = quat.Q{W: math.Cos(0.2), Y: math.Sin(0.2)}
	return p
}

// 性质 1：减去根位移再逐帧加回，所有关节世界位置必须完全复原。
func TestRootMotionRoundTrip(t *testing.T) {
	s := testSkeleton(t)
	ref := testPose([3]float64{0, 1, 0})
	frame := testPose([3]float64{1.2, 1, -0.7}) // 根在世界坐标中发生位移
	root := s.Root()
	d := RootDisplacement(ref, frame, root)

	world := s.WorldTransforms(frame)
	restored := ApplyRootMotion(ExtractRootMotion(frame, root, d), root, d)
	gotWorld := s.WorldTransforms(restored)

	const eps = 1e-12
	if rmse := PosRMSE(world, gotWorld, nil); rmse > eps {
		t.Fatalf("复原 RMSE = %v，期望严格为 0（容差 %v）", rmse, eps)
	}
	if m := MaxAbsDelta(world, gotWorld, nil); m > eps {
		t.Fatalf("复原单坐标最大残差 = %v，期望 0", m)
	}
}

// 性质 2：只减不加时，每个子骨骼的世界位置偏差向量恒为 -d，偏差长度恒为 |d|。
func TestExtractOnlyBreaksChildrenByRootDelta(t *testing.T) {
	s := testSkeleton(t)
	ref := testPose([3]float64{0, 1, 0})
	frame := testPose([3]float64{1.2, 1, -0.7})
	root := s.Root()
	children := s.ChildJoints()
	d := RootDisplacement(ref, frame, root)
	dNorm := Norm(d)

	world := s.WorldTransforms(frame)
	extractedWorld := s.WorldTransforms(ExtractRootMotion(frame, root, d))

	const eps = 1e-12
	// 逐关节：偏差向量 = -d（方向），长度 = |d|（破坏量与根位移的关系）。
	for _, j := range children {
		delta := sub(extractedWorld[j].Pos, world[j].Pos)
		for k := 0; k < 3; k++ {
			if math.Abs(delta[k]+d[k]) > eps {
				t.Fatalf("关节 %d 偏差分量 %d = %v，期望 -d[%d]=%v", j, k, delta[k], k, -d[k])
			}
		}
		if math.Abs(Norm(delta)-dNorm) > eps {
			t.Fatalf("关节 %d 破坏量 = %v，期望根位移长度 %v", j, Norm(delta), dNorm)
		}
	}
	// 子关节集合上的 RMSE 同样等于 |d|，因为每个关节偏差长度都相同。
	if rmse := PosRMSE(world, extractedWorld, children); math.Abs(rmse-dNorm) > eps {
		t.Fatalf("破坏 RMSE = %v，期望 %v", rmse, dNorm)
	}
}

// 抽取不应改动任何旋转与子骨骼局部平移，只改写根的世界平移。
func TestExtractPreservesLocalPose(t *testing.T) {
	s := testSkeleton(t)
	root := s.Root()
	frame := testPose([3]float64{1.2, 1, -0.7})
	d := [3]float64{1.2, 0, -0.7}
	got := ExtractRootMotion(frame, root, d)

	const eps = 1e-12
	for i := range frame.Rot {
		if quat.Angle(got.Rot[i], frame.Rot[i]) > eps {
			t.Fatalf("关节 %d 旋转被根运动抽取改变", i)
		}
	}
	for i := range frame.Pos {
		if i == root {
			continue
		}
		for k := 0; k < 3; k++ {
			if math.Abs(got.Pos[i][k]-frame.Pos[i][k]) > eps {
				t.Fatalf("子关节 %d 的局部平移被改动", i)
			}
		}
	}
	for k := 0; k < 3; k++ {
		if math.Abs(got.Pos[root][k]-(frame.Pos[root][k]-d[k])) > eps {
			t.Fatalf("根平移未按世界坐标减去 d")
		}
	}
}
