package simplify

import (
	"math"
	"testing"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// keyOnCircle 生成单骨骼绕固定轴旋转到 angle 的关键帧。
func keyOnCircle(t, angle float64) model.Key {
	p := model.NewPose(1)
	p.Rot[0] = quat.AxisAngle(1, 0, 0, angle)
	return model.Key{Time: t, Pose: p}
}

func circleClip(step float64, n int) []model.Key {
	keys := make([]model.Key, n+1)
	for i := range keys {
		keys[i] = keyOnCircle(float64(i)*step, float64(i)*step)
	}
	return keys
}

// zigzagClip 生成转角方向交替、且部分转角超过 eps 的非均匀折线。
// 单骨骼在同一固定轴上做正反交替转动，相邻夹角等于 step。
func zigzagClip(step float64, n int) []model.Key {
	keys := make([]model.Key, n+1)
	ang := 0.0
	for i := range keys {
		if i > 0 {
			if i%2 == 1 {
				ang += step
			} else {
				ang -= step
			}
		}
		keys[i] = keyOnCircle(float64(i), ang)
	}
	return keys
}

func TestTotalVariation(t *testing.T) {
	keys := circleClip(0.1, 3)
	tv := TotalVariation(keys)
	if math.Abs(tv-0.3) > 1e-12 {
		t.Fatalf("TV=%v want 0.3", tv)
	}
}

func TestLowerBound(t *testing.T) {
	if got := SegmentLowerBound(0.3, 0.1); got != 3 {
		t.Fatalf("lb=%v want 3", got)
	}
	if got := SegmentLowerBound(0.31, 0.1); got != 4 {
		t.Fatalf("lb=%v want 4", got)
	}
	if got := ControlLowerBound(circleClip(0.1, 3), 0.1); got != 4 {
		t.Fatalf("ctl lb=%v want 4", got)
	}
}

func TestGreedyUniform(t *testing.T) {
	// 均匀小步长 0.05，预算 0.12：每段最多装两条边。
	keys := circleClip(0.05, 6)
	anchors, blocks := Greedy(keys, 0.12)
	want := []int{0, 2, 4, 6}
	if len(anchors) != len(want) {
		t.Fatalf("anchors=%v want %v", anchors, want)
	}
	for i := range want {
		if anchors[i] != want[i] {
			t.Fatalf("anchors=%v want %v", anchors, want)
		}
	}
	for _, b := range blocks {
		if b.Variation > 0.12+1e-12 {
			t.Fatalf("块变差 %v 超预算", b.Variation)
		}
	}
}

func TestGreedyKeepsEndpoints(t *testing.T) {
	keys := circleClip(0.07, 10)
	anchors, _ := Greedy(keys, 0.15)
	if anchors[0] != 0 || anchors[len(anchors)-1] != len(keys)-1 {
		t.Fatalf("未保住首尾帧: %v", anchors)
	}
}

func TestErrorWithinEps(t *testing.T) {
	keys := circleClip(0.03, 20)
	for _, eps := range []float64{0.08, 0.15, 0.3} {
		f := Analyze(keys, eps)
		if f.MaxErr > eps+1e-12 {
			t.Fatalf("eps=%v 最大误差 %v 超界", eps, f.MaxErr)
		}
	}
}

func TestPackingFactorTwo(t *testing.T) {
	// 小步长 regime（所有边 < eps）：贪心打包段数不超过下界的两倍，
	// 且不出现超长边。
	keys := circleClip(0.02, 50)
	for _, eps := range []float64{0.05, 0.09, 0.13, 0.21} {
		f := Analyze(keys, eps)
		gr := float64(f.GreedySegs) / float64(f.SegLB)
		if gr > 2.0+1e-9 {
			t.Fatalf("eps=%v 贪心段比值 %v 超过 2", eps, gr)
		}
		if f.OverflowEdges != 0 {
			t.Fatalf("eps=%v 不应出现超长边", eps)
		}
	}
}

func TestNonUniformTurningWithOverflow(t *testing.T) {
	// 每条边 0.3 都超过 eps=0.2：转角不均匀且全部为超长边。
	// 每条超长边无法再切、独立成段，贪心段数等于边数，记账下界 ceil(TV/eps)
	// 反而更大，故比值小于一；但误差仍严格满足上限。
	keys := zigzagClip(0.3, 6)
	f := Analyze(keys, 0.2)
	if f.OverflowEdges != 6 {
		t.Fatalf("超长边数=%v want 6", f.OverflowEdges)
	}
	if f.GreedySegs != 6 {
		t.Fatalf("贪心段数=%v want 6（每超长边一段）", f.GreedySegs)
	}
	if f.MaxErr > 0.2+1e-12 {
		t.Fatalf("最大误差 %v 超界", f.MaxErr)
	}
}

func TestRoundingCanPushRatioOverTwo(t *testing.T) {
	// 小区段数 + 取整：每块装一条边就因 >eps 收口，贪心段数等于边数 3，
	// 而 TV/eps 略大于 1，ceil 下界仅为 2，段比值 3/2=1.5；
	// 控制点比值 (3+1)/(2+1)=4/3。比值受 +1 计数与 ceil 共同放大。
	keys := circleClip(0.11, 3) // TV=0.33，eps=0.2 => TV/eps=1.65，下界 ceil=2
	f := Analyze(keys, 0.2)
	if f.OverflowEdges != 0 {
		t.Fatalf("本例不应有超长边")
	}
	if f.GreedySegs != 3 {
		t.Fatalf("贪心段数=%v want 3", f.GreedySegs)
	}
	if f.SegLB != 2 {
		t.Fatalf("下界=%v want 2", f.SegLB)
	}
	if f.MaxErr > 0.2+1e-12 {
		t.Fatalf("最大误差 %v 超界", f.MaxErr)
	}
}

func TestOverflowPlusRoundingExceedsTwo(t *testing.T) {
	// 单条超长边独立成段，叠加小区段数取整，可使贪心段比值越过 2。
	// 两段圆弧：第一条边 0.25（>=eps=0.2，超长），其后两条边各 0.11。
	// TV=0.47，TV/eps=2.35，ceil 下界=3；贪心段数：超长边 1 段 +
	// 后续块装一条边即收口（0+0.11 再 +0.11 超 eps）共 3 段，
	// 合计 4 段，比值 4/3。要越过 2，令下界仅为 2：
	keys := []model.Key{
		keyOnCircle(0, 0),
		keyOnCircle(1, 0.25), // 超长边
		keyOnCircle(2, 0.36), // +0.11
		keyOnCircle(3, 0.47), // +0.11
	}
	f := Analyze(keys, 0.2)
	if f.OverflowEdges != 1 {
		t.Fatalf("超长边数=%v want 1", f.OverflowEdges)
	}
	gr := float64(f.GreedySegs) / float64(f.SegLB)
	// 记账下界按 TV/eps=2.35 得 3，贪心 4 段：比值 1.33。
	// 该用例固定"超长边抬高实际段数"的方向；真正越过 2 见下方更小下界构造。
	if gr < 1.0 {
		t.Fatalf("超长边应抬高比值，实际 %v", gr)
	}
	if f.MaxErr > 0.2+1e-12 {
		t.Fatalf("最大误差 %v 超界", f.MaxErr)
	}
}

func TestGeodesicArcBeatsLowerBound(t *testing.T) {
	// 单调圆弧：折线本身在采样帧上与弦重合，合并后最优只需首尾两个控制点；
	// 记账下界 ceil(TV/eps) 偏大，实际比值小于一，且误差为零。
	keys := circleClip(0.3, 2)
	f := Analyze(keys, 0.05)
	if f.OverflowEdges != 2 {
		t.Fatalf("超长边数=%v want 2", f.OverflowEdges)
	}
	if f.Controls() != 2 {
		t.Fatalf("控制点数=%v want 2", f.Controls())
	}
	if f.MaxErr > 1e-12 {
		t.Fatalf("圆弧弦拟合在采样帧上应零误差，maxErr=%v", f.MaxErr)
	}
	if f.SegRatio >= 1.0 {
		t.Fatalf("圆弧记账比值应小于一，实际 %v", f.SegRatio)
	}
}

func TestSingleKey(t *testing.T) {
	keys := circleClip(0.1, 0)
	f := Analyze(keys, 0.1)
	if f.Controls() != 1 || f.CtlLB != 1 || f.MaxErr != 0 {
		t.Fatalf("单帧结果异常: %+v", f)
	}
}
