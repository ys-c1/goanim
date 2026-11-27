package twobone

import (
	"math"
	"testing"

	"goanim/internal/vec3"
)

func testChain() Chain {
	return Chain{
		Root: vec3.V{}, R1: 2, R2: 1,
		Pole: vec3.V{Z: 1}, Ref: vec3.V{Y: 1},
	}
}

// 重合条件 d=R1+R2（伸直）与 d=|R1-R2|（对折）处两解必须合一。
func TestCoincidenceAtBoundaries(t *testing.T) {
	c := testChain()
	for _, d := range []float64{c.DMax(), c.DMin()} {
		fr := c.Solve(0, vec3.V{X: d}, nil)
		if !fr.Singular || fr.Branch != BranchCoinc {
			t.Fatalf("d=%v 应为两解重合奇异点，得到 singular=%v branch=%d", d, fr.Singular, fr.Branch)
		}
		// 重合时肘部落在肩-腕连线上。
		if math.Abs(vec3.Cross(fr.ElbowDir, vec3.V{X: 1}).X)+math.Abs(vec3.Cross(fr.ElbowDir, vec3.V{X: 1}).Y) > 1e-9 {
			t.Fatalf("d=%v 重合点肘部方向应沿目标轴", d)
		}
	}
}

// 区间内部必须有两个不同的解析解，分支号相反。
func TestTwoBranchesInterior(t *testing.T) {
	c := testChain()
	// 首帧无历史时两次独立求解取同一默认支；用两个对称的历史点
	// 分别把跟踪器拉到 plus / minus 两个解析解。
	frPlus := c.Solve(0, vec3.V{X: 2}, &vec3.V{X: 1, Y: 0, Z: 1})
	frMinus := c.Solve(0, vec3.V{X: 2}, &vec3.V{X: 1, Y: 0, Z: -1})
	if frPlus.Branch == BranchCoinc || frMinus.Branch == BranchCoinc {
		t.Fatalf("区间内不应重合: %d vs %d", frPlus.Branch, frMinus.Branch)
	}
	if frPlus.Branch == frMinus.Branch {
		t.Fatalf("两个历史点应选出相反分支，均为 %d", frPlus.Branch)
	}
	// 两个肘部关于目标轴对称，到肩距离均为 R1。
	if math.Abs(vec3.Norm(frPlus.Elbow)-c.R1) > 1e-9 || math.Abs(vec3.Norm(frMinus.Elbow)-c.R1) > 1e-9 {
		t.Fatal("肘部到肩关节距离应等于上臂长")
	}
}

// 连续性跟踪：缓慢移动目标时肘部位置必须逐帧连续（无跳变）。
func TestContinuousTracking(t *testing.T) {
	c := testChain()
	var prev *vec3.V
	var prevElbow vec3.V
	for i := 0; i <= 400; i++ {
		tg := vec3.V{X: 2 + 0.5*math.Cos(float64(i)*0.05), Y: 0.5 * math.Sin(float64(i)*0.05)}
		fr := c.Solve(float64(i)*0.01, tg, prev)
		if i > 0 && !fr.Singular && vec3.Norm(vec3.Sub(fr.Elbow, prevElbow)) > 0.05 {
			t.Fatalf("帧 %d 肘部不连续，跳变 %v", i, vec3.Norm(vec3.Sub(fr.Elbow, prevElbow)))
		}
		prevElbow = fr.Elbow
		e := fr.Elbow
		prev = &e
	}
}

// 固定系分支号在区间内部（非重合点）保持稳定符号。
func TestFixedLabelStable(t *testing.T) {
	c := testChain()
	fr := c.Solve(0, vec3.V{X: 1.5, Y: 0.8}, nil)
	if fr.Branch != BranchPlus && fr.Branch != BranchMinus {
		t.Fatal("非重合点必须给出明确分支号")
	}
	if math.IsNaN(fr.ThetaDeg) || fr.ThetaDeg < 0 || fr.ThetaDeg > 180 {
		t.Fatalf("肘部参考夹角应在 [0,180] 度内，得到 %v", fr.ThetaDeg)
	}
}

// 不可达目标钳制到边界，且标记 Clamped。
func TestClampUnreachable(t *testing.T) {
	c := testChain()
	fr := c.Solve(0, vec3.V{X: 4}, nil)
	if !fr.Clamped || !fr.Singular || math.Abs(fr.DistEff-c.DMax()) > 1e-12 {
		t.Fatal("超出 dmax 的目标应钳制到伸直奇异点")
	}
}
