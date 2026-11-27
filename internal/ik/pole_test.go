package ik

import (
	"math"
	"strconv"
	"testing"
)

const deg = 180 / math.Pi

// 确定性伪噪声，避免试验结果不可复现。
func noise(seed int, amp float64) float64 {
	x := uint32(seed*1103515245 + 12345)
	x = (x >> 16) & 0x7fff
	return amp * (float64(x)/16384.0 - 0.5) // [-amp/2, amp/2)
}

// 实验几何：肩在原点，目标沿 z 轴 d=1.6，a=1.0，b=1.0。
func fixture(t *testing.T) (ElbowCircle, Vec3, Vec3) {
	t.Helper()
	s := Vec3{0, 0, 0}
	tgt := Vec3{0, 0, 1.6}
	g, err := ElbowGeometry(s, tgt, 1.0, 1.0)
	if err != nil {
		t.Fatalf("几何构造失败: %v", err)
	}
	return g, s, tgt
}

// poleFor 按目标滚动角构造极向量：横向部分取 e1/e2 平面内的正确方向并
// 缩放 s 倍，再叠加轴向分量 k。s/k 越小，横向占比越低，越接近平行退化。
func poleFor(g ElbowCircle, phi, s, k float64) Vec3 {
	trans := vadd(vscale(g.E1, math.Cos(phi)), vscale(g.E2, math.Sin(phi)))
	return vadd(vscale(trans, s), vscale(g.N, k))
}

func TestPoleRollThreeGroups(t *testing.T) {
	g, _, _ := fixture(t)

	// 三组极向量：横向方向不同，第三组横向仅 1e-6 量级，与连线近平行。
	truth := []float64{35 * math.Pi / 180, -120 * math.Pi / 180, 60 * math.Pi / 180}
	sTrans := []float64{1.0, 1.0, 1e-6} // 横向分量尺度
	axial := []float64{0.0, 0.3, 1.0}   // 轴向分量；组3 横向占比约 1e-6
	poles := make([]Vec3, 3)
	for i := range truth {
		poles[i] = poleFor(g, truth[i], sTrans[i], axial[i])
	}
	const eps = 1e-9 // 退化阈值：横向分量相对长度低于它即判退化
	const tol = 0.1  // 非退化组一致性容差（度）

	t.Logf("肘圆: C=%+v R=%.6f n=%+v e1=%+v e2=%+v", g.C, g.R, g.N, g.E1, g.E2)
	t.Log("== 精确构造：极向量按目标滚动角生成，肘点由同一滚动角生成，两路径应严格一致 ==")
	for i := range poles {
		elbow := g.ElbowAt(truth[i])
		phiPole, degenP := g.RollFromPole(poles[i], eps)
		phiElbow, degenE := g.RollFromElbow(elbow)
		t.Logf("组%d 极向量=%+v 与连线夹角=%9.5f° 退化=%v | 极向量滚动角=%10.6f° 肘点反算=%10.6f° 真值=%8.2f° 差值=%.2e°",
			i+1, poles[i], g.PoleAngle(poles[i]), degenP,
			phiPole*deg, phiElbow*deg, truth[i]*deg,
			math.Abs(phiPole-phiElbow)*deg)
		if degenP || degenE {
			t.Errorf("组%d: 精确构造不应退化", i+1)
		}
		if math.Abs(phiPole-phiElbow) > 1e-9 {
			t.Errorf("组%d: 精确构造下两路径不一致", i+1)
		}
		if math.Abs(phiPole-truth[i]) > 1e-9 {
			t.Errorf("组%d: 未还原真值", i+1)
		}
	}

	t.Log("== 带噪声：极向量与肘点各加 1e-7 量级扰动，模拟测量/求解误差 ==")
	for i := range poles {
		elbow := g.ElbowAt(truth[i])
		pNoisy := poles[i]
		pNoisy.X += noise(i+1, 2e-7)
		pNoisy.Y += noise(i+8, 2e-7)
		pNoisy.Z += noise(i+16, 2e-7)
		eNoisy := elbow
		eNoisy.X += noise(i+32, 2e-7)
		eNoisy.Y += noise(i+64, 2e-7)
		eNoisy.Z += noise(i+128, 2e-7)

		phiPole, degenP := g.RollFromPole(pNoisy, eps)
		phiElbow, degenE := g.RollFromElbow(eNoisy)
		tag := ""
		switch {
		case degenP:
			tag = "【退化：极向量与连线平行，滚动角不可定义，标记】"
		case math.Abs(phiPole-phiElbow)*deg > tol:
			tag = "【不一致：超过 0.1° 容差，标记】"
		}
		poleErr := math.NaN()
		if !degenP {
			poleErr = math.Abs(phiPole-truth[i]) * deg
		}
		t.Logf("组%d 退化=%v | 极向量滚动角=%10s° 肘点反算=%10.4f° 两路径差=%9s° 极向量对真值误差=%9s° %s",
			i+1, degenP,
			numOrNaN(phiPole*deg), phiElbow*deg,
			numOrNaN(math.Abs(phiPole-phiElbow) * deg),
			numOrNaN(poleErr), tag)
		if degenE {
			t.Errorf("组%d: 肘点反算不应退化（肘圆半径非零）", i+1)
		}
		if i < 2 && (degenP || math.Abs(phiPole-phiElbow)*deg > tol) {
			t.Errorf("组%d: 非退化组应在容差内一致", i+1)
		}
		if i == 2 && !degenP && math.Abs(phiPole-phiElbow)*deg <= tol {
			t.Errorf("组3 近平行极向量理应在噪声下失稳，试验设计需复核")
		}
	}
}

func numOrNaN(x float64) string {
	if math.IsNaN(x) {
		return "   NaN"
	}
	return strconv.FormatFloat(x, 'f', 4, 64)
}

func TestStrictParallelIsDegenerate(t *testing.T) {
	g, _, _ := fixture(t)
	for _, p := range []Vec3{{0, 0, 1}, {0, 0, -2}} {
		if phi, degen := g.RollFromPole(p, 0); !degen || !math.IsNaN(phi) {
			t.Fatalf("严格平行极向量 %+v 必须判退化", p)
		}
	}
}

// 工程阈值：横向相对分量低于 eps 即视为平行退化，近平行极向量被提前拦下。
func TestNearParallelThresholdGuard(t *testing.T) {
	g, _, _ := fixture(t)
	p := poleFor(g, 60*math.Pi/180, 1e-6, 1.0) // 横向占比 1e-6
	if _, degen := g.RollFromPole(p, 1e-5); !degen {
		t.Fatal("横向占比 1e-6 低于阈值 1e-5，应判退化")
	}
	if _, degen := g.RollFromPole(p, 1e-9); degen {
		t.Fatal("横向占比 1e-6 高于阈值 1e-9，不应判退化")
	}
}

// 一一对应：扫一周滚动角，极向量反算必须单调无重复地覆盖一周。
func TestRollBijection(t *testing.T) {
	g, _, _ := fixture(t)
	const steps = 360
	prev := -math.Pi
	for k := 0; k < steps; k++ {
		phi := -math.Pi + 2*math.Pi*float64(k)/float64(steps)
		elbow := g.ElbowAt(phi)
		// 用肘点径向方向充当极向量（天然垂直于连线）。
		pole := vsub(elbow, g.C)
		got, degen := g.RollFromPole(pole, 0)
		if degen {
			t.Fatal("横向极向量不应退化")
		}
		diff := math.Atan2(math.Sin(got-phi), math.Cos(got-phi))
		if math.Abs(diff) > 1e-12 {
			t.Fatalf("滚动角往返失败: 输入 %.4f° 输出 %.4f°", phi*deg, got*deg)
		}
		if k > 0 && got <= prev {
			t.Fatalf("反算非单调：%f° 出现在 %f° 之后，存在重复", got*deg, prev*deg)
		}
		prev = got
	}
}

func TestZeroRollMatchesPoleBasis(t *testing.T) {
	g, _, _ := fixture(t)
	// e1 方向即零滚动参考方向。
	phi, degen := g.RollFromPole(g.E1, 0)
	if degen || math.Abs(phi) > 1e-12 {
		t.Fatalf("e1 方向滚动角应为 0，得到 %f°", phi*deg)
	}
	phi, _ = g.RollFromPole(g.E2, 0)
	if math.Abs(phi-math.Pi/2) > 1e-12 {
		t.Fatalf("e2 方向滚动角应为 +90°，得到 %f°", phi*deg)
	}
}
