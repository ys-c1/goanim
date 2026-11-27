package eval

import (
	"math"
	"testing"

	"goanim/internal/quat"
)

// TestSlerpChordBound 在所有曲线、所有密网格点上验证 e ≤ h²M/16（度）。
func TestSlerpChordBound(t *testing.T) {
	const T, δ, tolDeg = 1.0, 1.0 / 120.0, 1.0
	curves := DefaultCurves()
	m := MaxAnalyticD2(curves, T)
	for _, h := range []float64{1.0 / 50.0, 1.0 / 25.0, 1.0 / 10.0} {
		snap := TakeSnapshots(curves, T, h)
		bound := h*h*m/16*rad2deg + 1e-9
		grid := int(math.Round(T / δ))
		for k := 1; k < grid; k++ {
			tt := float64(k) * δ
			gt := GroundTruth(curves, tt)
			sp := SnapshotPose(snap, tt)
			for j := range gt {
				e := quat.Angle(gt[j], sp[j]) * rad2deg
				if e > bound {
					t.Fatalf("h=%v t=%v bone=%d 误差 %.6f° 超过界 %.6f°", h, tt, j, e, bound)
				}
			}
		}
		_ = tolDeg
	}
}

// TestMidpointCoefficient 用纯二次曲线（θ″ 恒定）核对中点误差系数 1/16。
// 中点是最坏点，理论值 e = h²|θ″|/16。
func TestMidpointCoefficient(t *testing.T) {
	const d2 = 2.4 // 弧度/秒²，θ(t)=1.2t²
	c := BoneCurve{
		Axis: [3]float64{0, 0, 1},
		Ang:  func(tt float64) float64 { return 0.5 * d2 * tt * tt },
		D2:   func(tt float64) float64 { return d2 },
	}
	for _, h := range []float64{0.04, 0.1, 0.2} {
		snap := TakeSnapshots([]BoneCurve{c}, 1.0, h)
		tt := h / 2 // 第一段中点
		gt := GroundTruth([]BoneCurve{c}, tt)
		sp := SnapshotPose(snap, tt)
		got := quat.Angle(gt[0], sp[0])
		want := h * h * d2 / 16
		if math.Abs(got-want) > 1e-10 {
			t.Fatalf("h=%v 中点误差 %.3e 与 h²θ″/16=%.3e 不符", h, got, want)
		}
	}
}

// TestThreeFrameEstimator 三帧中心差分对解析二阶导的误差应为 O(δ²)。
func TestThreeFrameEstimator(t *testing.T) {
	curves := DefaultCurves()
	c := curves[0] // 0.6 sin(2πt)+0.4t
	for _, δ := range []float64{1.0 / 60.0, 1.0 / 120.0, 1.0 / 240.0} {
		tt := 0.37
		est := EstimateD2Scalar(c, tt, δ)
		want := c.D2(tt)
		// 截断误差主项 δ²θ⁽⁴⁾/12，放宽容差。
		lim := δ*δ*0.6*math.Pow(2*math.Pi, 4)/12 + 1e-9
		if math.Abs(est-want) > lim {
			t.Fatalf("δ=%v 差分 %.6f 解析 %.6f 偏差超 O(δ²) 界 %.2e", δ, est, want, lim)
		}
	}
}

// TestQuatEstimatorMatchesScalar 纯姿态三帧差分应与标量角度差分一致。
func TestQuatEstimatorMatchesScalar(t *testing.T) {
	c := DefaultCurves()[3]
	const δ = 1.0 / 120.0
	for k := 1; k < 100; k++ {
		tt := float64(k) * δ
		q0 := AxisAngle(c.Axis, c.Ang(tt-δ))
		q1 := AxisAngle(c.Axis, c.Ang(tt))
		q2 := AxisAngle(c.Axis, c.Ang(tt+δ))
		got := EstimateD2Quat(c.Axis, q0, q1, q2, δ)
		want := EstimateD2Scalar(c, tt, δ)
		if math.Abs(got-want) > 1e-7 {
			t.Fatalf("t=%v 纯姿态差分 %.6f 与标量差分 %.6f 不一致", tt, got, want)
		}
	}
}

// TestQuadraticScaling 间隔翻倍，实测最大误差应近似 ×4。
func TestQuadraticScaling(t *testing.T) {
	const T, δ, tolDeg = 1.0, 1.0 / 120.0, 1.0
	curves := DefaultCurves()
	mAna := MaxAnalyticD2(curves, T)
	mEst, _ := MaxEstimatedD2(curves, T, δ)
	r1 := Evaluate(curves, T, δ, 1.0/50.0, tolDeg, mAna, mEst)
	r2 := Evaluate(curves, T, δ, 1.0/25.0, tolDeg, mAna, mEst)
	q := r2.MaxErrDeg / r1.MaxErrDeg
	// 密网格采点不总落在段中点，且差分 M̂ 略低于解析 M，允许 0.3 的离散偏差，
	// 但必须显著区别于线性律（×2）。
	if math.Abs(q-4) > 0.3 {
		t.Fatalf("h 翻倍误差比 %.3f，偏离 4 过多", q)
	}
}
