package layer

import (
	"math"
	"testing"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// deg 由角度（度）与轴构造单位四元数。
func deg(axis [3]float64, d float64) quat.Q {
	return quat.FromAxisAngle(axis, d*math.Pi/180)
}

// mkPose 按每骨旋转构造位姿，平移取骨序号相关的非零值。
func mkPose(qs ...quat.Q) model.Pose {
	p := model.NewPose(len(qs))
	for j, q := range qs {
		p.Rot[j] = q
		p.Pos[j] = [3]float64{0.1 * float64(j+1), -0.2, 0.05*float64(j) + 0.01}
	}
	return p
}

// running 跑步基础动画的某时刻。
func running() model.Pose {
	return mkPose(
		deg([3]float64{0, 0, 1}, 12),
		deg([3]float64{1, 0, 0}, 35),
		deg([3]float64{1, 0, 0}, -40),
		deg([3]float64{0, 1, 0}, 6),
	)
}

// reference 参考帧 = 首帧（带非平凡姿态，用来暴露"参考帧被重复计入"）。
func reference() model.Pose {
	return mkPose(
		deg([3]float64{0, 0, 1}, 5),
		deg([3]float64{1, 0, 0}, 8),
		deg([3]float64{1, 0, 0}, -6),
		deg([3]float64{0, 1, 0}, 3),
	)
}

// breathing 呼吸层：参考帧上叠一层小幅起伏。
func breathing() model.Pose {
	p := reference()
	for j := range p.Rot {
		p.Rot[j] = p.Rot[j].Mul(deg([3]float64{1, 0, 0}, 2.0+0.5*float64(j))).Normalize()
		p.Pos[j][1] += 0.02
	}
	return p
}

// hit 受击层：参考帧上叠一记较大的整体扭转。
func hit() model.Pose {
	p := reference()
	for j := range p.Rot {
		p.Rot[j] = p.Rot[j].Mul(deg([3]float64{0, 0, 1}, 18.0-4.0*float64(j))).Normalize()
		p.Pos[j][0] -= 0.15
	}
	return p
}

func allNear(t *testing.T, got, want model.Pose, tolDeg float64, what string) {
	t.Helper()
	if len(got.Rot) != len(want.Rot) {
		t.Fatalf("%s: 骨骼数 %d != %d", what, len(got.Rot), len(want.Rot))
	}
	for j := range got.Rot {
		if d := quat.Angle(got.Rot[j], want.Rot[j]) * 180 / math.Pi; d > tolDeg {
			t.Errorf("%s: bone=%d 偏差 %.9f° > %.9f°", what, j, d, tolDeg)
		}
	}
}

// TestIdentityWeightZero 恒等性：w=0 时叠加后的位姿与不叠加时逐关节逐分量全等。
// 用 == 比较四元数分量，因为 Apply 在 w=0 时走原样拷贝分支。
func TestIdentityWeightZero(t *testing.T) {
	for _, tc := range []struct {
		name string
		lay  model.Pose
	}{{"breathing", breathing()}, {"hit", hit()}} {
		d, err := Delta(reference(), tc.lay)
		if err != nil {
			t.Fatal(err)
		}
		bases := []model.Pose{running(), reference(), model.NewPose(4)}
		for bi, base := range bases {
			got, err := Apply(base, d, 0)
			if err != nil {
				t.Fatal(err)
			}
			for j := range base.Rot {
				if got.Rot[j] != base.Rot[j] {
					t.Errorf("%s base=%d bone=%d: w=0 旋转不等: %+v != %+v", tc.name, bi, j, got.Rot[j], base.Rot[j])
				}
				if got.Pos[j] != base.Pos[j] {
					t.Errorf("%s base=%d bone=%d: w=0 平移不等: %+v != %+v", tc.name, bi, j, got.Pos[j], base.Pos[j])
				}
			}
		}
	}
}

// TestIdentityWhenLayerEqualsRef 恒等性的另一条件：叠加层本身等于参考帧时 D=单位元，
// 任意 w 下叠加结果都与基础动画重合。
func TestIdentityWhenLayerEqualsRef(t *testing.T) {
	d, err := Delta(reference(), reference())
	if err != nil {
		t.Fatal(err)
	}
	for _, w := range []float64{0, 0.5, 1} {
		got, err := Apply(running(), d, w)
		if err != nil {
			t.Fatal(err)
		}
		allNear(t, got, running(), 1e-12, "layer==ref")
	}
}

// TestDeltaSubtractsRef 证明 D 是"层减去参考帧"，即 D = ref⁻¹ ⊗ layer，且 ref ⊗ D = layer。
func TestDeltaSubtractsRef(t *testing.T) {
	ref := reference()
	lay := breathing()
	d, err := Delta(ref, lay)
	if err != nil {
		t.Fatal(err)
	}
	for j := range ref.Rot {
		r := ref.Rot[j].Normalize()
		want := r.Conj().Mul(lay.Rot[j].Normalize()).Normalize()
		if quat.Angle(d.Rot[j], want) > 1e-12 {
			t.Errorf("bone=%d: D=%+v 不等于 ref⁻¹⊗layer", j, d.Rot[j])
		}
		// 还原：ref ⊗ D 必须回到层的绝对姿态。
		if got := r.Mul(d.Rot[j]).Normalize(); quat.Angle(got, lay.Rot[j]) > 1e-12 {
			t.Errorf("bone=%d: ref⊗D 未还原 layer，偏差 %.3e°", j, quat.Angle(got, lay.Rot[j])*180/math.Pi)
		}
	}
}

// TestMissedRefDoublesReference 证明"漏减参考帧会把参考帧计入两次"。
//
// 让层恰好停在参考帧上（ℓ=r）：正确写法偏移为零，基础动画原样保留；
// 漏减写法 out = b ⊗ ℓ^w 变成 b ⊗ r^w，凭空多乘一个参考帧姿态。
// w=1 且 b=r 时得到 r²，与 r 的夹角正好等于 r 自身的整角。
func TestMissedRefDoublesReference(t *testing.T) {
	ref := reference()

	// 漏减写法：层停在参考帧上，基础动画仍被整体带歪。
	for j := range ref.Rot {
		dev := quat.Angle(ref.Rot[j], ref.Rot[j].Mul(ref.Rot[j]).Normalize()) * 180 / math.Pi
		wrong, err := ApplyMissedRef(ref, ref, 1)
		if err != nil {
			t.Fatal(err)
		}
		if math.Abs(quat.Angle(wrong.Rot[j], ref.Rot[j])*180/math.Pi-dev) > 1e-9 {
			t.Errorf("bone=%d: 漏减写法的额外偏差应等于参考帧整角 %.6f°", j, dev)
		}
		if quat.Angle(wrong.Rot[j], ref.Rot[j].Mul(ref.Rot[j]).Normalize()) > 1e-12 {
			t.Errorf("bone=%d: 漏减写法结果不等于 ref²", j)
		}
	}

	// 正确写法：层停在参考帧上，基础动画不受任何影响。
	d, err := Delta(ref, ref)
	if err != nil {
		t.Fatal(err)
	}
	right, err := Apply(running(), d, 1)
	if err != nil {
		t.Fatal(err)
	}
	allNear(t, right, running(), 1e-12, "ℓ=r 正确写法")

	// b 取参考帧本身时，漏减写法额外偏差 = 参考帧自身整角（每骨）。
	for j := range ref.Rot {
		degRef := quat.Angle(quat.Identity(), ref.Rot[j]) * 180 / math.Pi
		if degRef < 1 {
			t.Fatalf("前置：参考帧 bone=%d 整角 %.3f° 太小，无法区分", j, degRef)
		}
		wrong, _ := ApplyMissedRef(ref, ref, 1)
		got := quat.Angle(wrong.Rot[j], ref.Rot[j]) * 180 / math.Pi
		if math.Abs(got-degRef) > 1e-9 {
			t.Errorf("bone=%d: 额外偏差 %.9f° 应等于参考帧整角 %.9f°", j, got, degRef)
		}
	}
}

// TestMissedRefDeviationGrowsWithWeight 漏减写法的偏差随 w 单调增大，且 w=0 时归零；
// 这正是"零权重掩盖了错误、一加权重整体就歪"的数值来源。
func TestMissedRefDeviationGrowsWithWeight(t *testing.T) {
	ref := reference()
	base := running()
	prev := -1.0
	for _, w := range []float64{0, 0.5, 1} {
		wrong, err := ApplyMissedRef(base, ref, w)
		if err != nil {
			t.Fatal(err)
		}
		dev := 0.0
		for _, d := range DeviationDeg(wrong, base) {
			dev += d
		}
		dev /= float64(len(base.Rot))
		if w == 0 && dev != 0 {
			t.Fatalf("漏减写法 w=0 偏差应为 0，实得 %.6f°", dev)
		}
		if dev <= prev && w > 0 {
			t.Fatalf("漏减写法偏差应随 w 增大: w=%v dev=%.6f° 不大于上一档 %.6f°", w, dev, prev)
		}
		prev = dev
	}
}

// TestWeightMidway w=0.5 应落在正确写法的几何中点：与 base 的夹角是全权重的一半。
func TestWeightMidway(t *testing.T) {
	ref := reference()
	d, err := Delta(ref, hit())
	if err != nil {
		t.Fatal(err)
	}
	base := running()
	full, err := Apply(base, d, 1)
	if err != nil {
		t.Fatal(err)
	}
	half, err := Apply(base, d, 0.5)
	if err != nil {
		t.Fatal(err)
	}
	for j := range base.Rot {
		f := quat.Angle(base.Rot[j], full.Rot[j]) * 180 / math.Pi
		h := quat.Angle(base.Rot[j], half.Rot[j]) * 180 / math.Pi
		if math.Abs(h-f/2) > 1e-9 {
			t.Errorf("bone=%d: 半权重偏差 %.9f° 应为全权重 %.9f° 的一半", j, h, f)
		}
	}
}

// TestRejectBadWeight w 越界应报错。
func TestRejectBadWeight(t *testing.T) {
	d, _ := Delta(reference(), hit())
	if _, err := Apply(running(), d, -0.1); err == nil {
		t.Fatal("负权重应报错")
	}
	if _, err := Apply(running(), d, 1.1); err == nil {
		t.Fatal("超 1 权重应报错")
	}
}
