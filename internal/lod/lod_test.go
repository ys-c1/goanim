package lod

import (
	"math"
	"testing"

	"goanim/internal/quat"
)

func TestFocalPx(t *testing.T) {
	// 90° 竖直视场、1080 高：tan(45°)=1，焦距恰为高的一半。
	c := Camera{FOV: math.Pi / 2, HeightPx: 1080}
	if got := c.FocalPx(); math.Abs(got-540) > 1e-9 {
		t.Fatalf("90° FOV 焦距应为 540，实际 %v", got)
	}
}

func TestPixelErrorMonotonic(t *testing.T) {
	// 核心命题：固定角度误差下，屏幕像素误差随距离严格单调下降。
	c := Camera{FOV: math.Pi / 3, HeightPx: 1080}
	const theta = 0.1
	prev := math.Inf(1)
	for d := 1.0; d < 100; d *= 1.5 {
		e := c.PixelError(theta, d)
		if !(e < prev) {
			t.Fatalf("像素误差未随距离单调下降：d=%v e=%v prev=%v", d, e, prev)
		}
		prev = e
	}
	// 显式核对导数符号：de/dd = -f*theta/d^2 < 0。
	d := 7.0
	eps := 1e-6
	deriv := (c.PixelError(theta, d+eps) - c.PixelError(theta, d-eps)) / (2 * eps)
	if deriv >= 0 {
		t.Fatalf("导数应为负，实际 %v", deriv)
	}
}

func TestSwitchDistanceScalesWithFrame(t *testing.T) {
	// 切换距离与画幅（竖直像素数）成正比。
	const theta, tol = 0.1, 1.0
	c1 := Camera{FOV: math.Pi / 3, HeightPx: 1080}
	c2 := Camera{FOV: math.Pi / 3, HeightPx: 2160}
	ratio := c2.SwitchDistance(theta, tol) / c1.SwitchDistance(theta, tol)
	if math.Abs(ratio-2) > 1e-9 {
		t.Fatalf("画幅翻倍切换距离应翻倍，实际比值 %v", ratio)
	}
}

func TestSwitchDistanceNarrowFOVFurther(t *testing.T) {
	// 同画幅下视场越窄、焦距越大、切换越远。
	const theta, tol, h = 0.1, 1.0, 1080.0
	d30 := Camera{FOV: 30 * math.Pi / 180, HeightPx: h}.SwitchDistance(theta, tol)
	d60 := Camera{FOV: 60 * math.Pi / 180, HeightPx: h}.SwitchDistance(theta, tol)
	d90 := Camera{FOV: 90 * math.Pi / 180, HeightPx: h}.SwitchDistance(theta, tol)
	if !(d30 > d60 && d60 > d90) {
		t.Fatalf("切换距离应随视场角增大而减小：%v %v %v", d30, d60, d90)
	}
	// 闭式值核对：d* = N*theta / (2*tan(F/2)*tol)。
	want := h * theta / (2 * math.Tan(math.Pi/6) * tol)
	if math.Abs(d60-want) > 1e-9 {
		t.Fatalf("60° 闭式切换距离不符：%v vs %v", d60, want)
	}
}

func TestMeasuredMatchesParaxialOnAxis(t *testing.T) {
	// 主轴附近小位移：完整透视与一阶近轴投影应高度一致。
	c := Camera{FOV: math.Pi / 6, HeightPx: 1080}
	hi := []Joint{{Pos: [3]float64{0, 0, 0}}}
	lo := []Joint{{Pos: [3]float64{0.001, 0.001, 0}}}
	// 相机在原点正前方 d=50，camY=0 使点落在主轴附近。
	got := c.MeasuredPixelError(hi, lo, 0, 50)
	want := c.ParaxialPixelError(hi, lo, 0, 50)
	if math.Abs(got-want)/want > 1e-4 {
		t.Fatalf("主轴附近实测与近轴应一致：meas=%v para=%v", got, want)
	}
}

func TestMeasuredErrorMonotonic(t *testing.T) {
	// 横向世界位移的实测屏幕误差随距离严格单调下降（切换距离公式的工况）。
	// 纵深位移沿视线方向时透视辐散项先增后减，不具单调性，故这里取纯横向。
	c := Camera{FOV: math.Pi / 2, HeightPx: 1080}
	// 两套关节仅 X 坐标不同，Y/Z 相同 -> 位移完全垂直于视线。
	hi := []Joint{{Pos: [3]float64{0, 0.2, 0}}, {Pos: [3]float64{0, 0.4, 0}}}
	lo := []Joint{{Pos: [3]float64{0.02, 0.2, 0}}, {Pos: [3]float64{0.02, 0.4, 0}}}
	prev := math.Inf(1)
	for d := 2.0; d < 400; d *= 1.4 {
		e := c.MeasuredPixelError(hi, lo, 0, d)
		if !(e < prev) {
			t.Fatalf("横向位移实测误差未单调下降：d=%v e=%v prev=%v", d, e, prev)
		}
		prev = e
	}
}

func TestMeasuredSwitchDistanceBracketsTolerance(t *testing.T) {
	// 二分求出的切换距离处，实测误差应恰为阈值。
	c := Camera{FOV: math.Pi / 3, HeightPx: 1080}
	q1 := quat.Identity()
	// 绕 X 轴的较大旋转，让两段链都产生明显横向位移（绕 Y 是骨骼自转会退化）。
	q2 := quat.Q{W: math.Cos(0.08), X: math.Sin(0.08)}.Normalize()
	hi := ForwardKinematics([3]float64{}, []quat.Q{q1, q1}, 0.4)
	lo := ForwardKinematics([3]float64{}, []quat.Q{q2, q2}, 0.4)
	if d := WorldDisplacement(hi, lo); d < 1e-3 {
		t.Fatalf("测试几何位移过小：%v", d)
	}
	const tol = 1.0
	d := c.MeasuredSwitchDistance(hi, lo, 0.3, tol)
	if math.IsNaN(d) {
		t.Fatal("未找到切换距离")
	}
	if got := c.MeasuredPixelError(hi, lo, 0.3, d); math.Abs(got-tol) > 1e-3 {
		t.Fatalf("切换距离处误差应为阈值：%v vs %v", got, tol)
	}
}

func TestEnvelopeDominatesEachPose(t *testing.T) {
	// 包络误差不得小于任一单帧误差。
	c := Camera{FOV: math.Pi / 3, HeightPx: 1080}
	mk := func(shift float64) [2][]Joint {
		return [2][]Joint{
			{{Pos: [3]float64{0, 0.2, 0}}},
			{{Pos: [3]float64{shift, 0.2, 0}}},
		}
	}
	poses := [][2][]Joint{mk(0.01), mk(0.03), mk(0.02)}
	const camY, dist = 0.0, 20.0
	env := c.EnvelopeMeasuredError(poses, camY, dist)
	for _, p := range poses {
		if single := c.MeasuredPixelError(p[0], p[1], camY, dist); single > env+1e-12 {
			t.Fatalf("包络 %v 小于单帧 %v", env, single)
		}
	}
	// 最大位移（0.03）那一帧应等于包络。
	want := c.MeasuredPixelError(poses[1][0], poses[1][1], camY, dist)
	if math.Abs(env-want) > 1e-12 {
		t.Fatalf("包络应取最大帧：%v vs %v", env, want)
	}
}

func TestResidualIndependentOfFocalLength(t *testing.T) {
	// 核心命题：实测/近轴残差比与焦距无关，故不同 FOV、画幅下相同。
	q1 := quat.Identity()
	q2 := quat.Q{W: math.Cos(0.1), X: math.Sin(0.1)}.Normalize()
	hi := ForwardKinematics([3]float64{}, []quat.Q{q1, q1}, 0.4)
	lo := ForwardKinematics([3]float64{}, []quat.Q{q2, q2}, 0.4)
	const camY, dist = 0.0, 15.0
	cams := []Camera{
		{FOV: 30 * math.Pi / 180, HeightPx: 1080},
		{FOV: 60 * math.Pi / 180, HeightPx: 1080},
		{FOV: 90 * math.Pi / 180, HeightPx: 1080},
		{FOV: 60 * math.Pi / 180, HeightPx: 2160},
	}
	base := cams[0].ResidualRatio(hi, lo, camY, dist)
	for _, c := range cams[1:] {
		if got := c.ResidualRatio(hi, lo, camY, dist); math.Abs(got-base) > 1e-12 {
			t.Fatalf("残差比应与焦距无关：%v vs %v", got, base)
		}
	}
}
