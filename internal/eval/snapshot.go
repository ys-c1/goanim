// Package eval 评测“快照插值代替原曲线”的姿态误差。
//
// 约定：
//   - 原曲线 r_j(t) 是第 j 根骨骼绕固定轴 a_j 的旋转，角度函数 θ_j(t)（弧度）。
//   - 快照：在原曲线上按等间隔 h 取样，段内用 quat.Slerp（即 clip.Eval 的
//     linear 路径）做短弧球面线性插值。
//   - 姿态差值：两姿态的夹角，按各骨骼 quat.Angle 的短弧夹角（度）取最大骨，
//     另附全骨均值。
//   - 二阶导：窗口取相邻三帧（帧间隔 δ）的中心差分，
//     θ̂″(t) = [θ(t+δ) − 2θ(t) + θ(t−δ)] / δ²，
//     符号约定与微积分一致：角度函数局部下凸（开口向上）为正，上凸为负；
//     线性弦（快照连线）在二阶导为正处落在曲线下方，插值误差带号为 −θ″。
//
// 误差律（测地角距离，即 quat.Angle）：
//
//	段内归一位置 u∈[0,1]：e(u) = ½u(1−u)h²|θ″|，
//	最坏点为段中点 u=½：   e_max = h²|θ″|/16，
//	故全局界 e ≤ h²M/16，M = max|θ″|；反解 h_max = √(16ε/M)。
// （1/8 是欧氏弦长线性插值的系数；四元数 slerp 是大圆弧测地线，
// 用测地角量误差时中点系数为 1/16。）
package eval

import (
	"math"

	"goanim/internal/quat"
)

// BoneCurve 是一根骨骼绕固定轴的一维角度曲线及其解析二阶导。
type BoneCurve struct {
	Axis [3]float64
	Ang  func(t float64) float64 // 角度（弧度）
	D2   func(t float64) float64 // 解析二阶导（弧度/秒²）
}

// AxisAngle 构造绕单位轴 axis 转 ang（弧度）的单位四元数。
func AxisAngle(axis [3]float64, ang float64) quat.Q {
	h := ang * 0.5
	s := math.Sin(h) / norm3(axis)
	return quat.Q{
		W: math.Cos(h),
		X: axis[0] * s,
		Y: axis[1] * s,
		Z: axis[2] * s,
	}
}

func norm3(a [3]float64) float64 {
	n := math.Sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])
	if n == 0 {
		return 1
	}
	return n
}

// DefaultCurves 构造 4 根骨骼的解析曲线（与默认 Bones=4 对齐）。
// 角度幅度都小于 π，保证短弧 slerp 与解析曲线走同一条测地线。
func DefaultCurves() []BoneCurve {
	return []BoneCurve{
		{
			Axis: [3]float64{1, 0, 0},
			Ang:  func(t float64) float64 { return 0.6*math.Sin(2*math.Pi*t) + 0.4*t },
			D2:   func(t float64) float64 { return -0.6 * 4 * math.Pi * math.Pi * math.Sin(2*math.Pi*t) },
		},
		{
			Axis: [3]float64{0, 1, 0},
			Ang:  func(t float64) float64 { return -0.5*math.Sin(4*math.Pi*t) + 0.25 },
			D2:   func(t float64) float64 { return 0.5 * 16 * math.Pi * math.Pi * math.Sin(4*math.Pi*t) },
		},
		{
			Axis: [3]float64{0, 0, 1},
			Ang:  func(t float64) float64 { return 1.2 * t * t },
			D2:   func(t float64) float64 { return 2.4 },
		},
		{
			Axis: [3]float64{1, 1, 1},
			Ang:  func(t float64) float64 { return 0.3 * math.Sin(6*math.Pi*t) },
			D2:   func(t float64) float64 { return -0.3 * 36 * math.Pi * math.Pi * math.Sin(6*math.Pi*t) },
		},
	}
}

// GroundTruth 返回曲线在 t 时刻的姿态。
func GroundTruth(curves []BoneCurve, t float64) []quat.Q {
	out := make([]quat.Q, len(curves))
	for j, c := range curves {
		out[j] = AxisAngle(c.Axis, c.Ang(t))
	}
	return out
}

// SnapshotSet 是一组等间隔快照（时间、姿态）。
type SnapshotSet struct {
	H    float64
	Time []float64
	Pose [][]quat.Q
}

// TakeSnapshots 在 [0, T] 上按间隔 h 对原曲线均匀取快照。
func TakeSnapshots(curves []BoneCurve, T, h float64) SnapshotSet {
	n := int(math.Round(T / h))
	ts := make([]float64, n+1)
	ps := make([][]quat.Q, n+1)
	for k := 0; k <= n; k++ {
		t := float64(k) * h
		ts[k] = t
		ps[k] = GroundTruth(curves, t)
	}
	return SnapshotSet{H: h, Time: ts, Pose: ps}
}

// SnapshotPose 用快照 slerp 求 t 时刻姿态：定位包围段后做短弧球面线性插值。
func SnapshotPose(s SnapshotSet, t float64) []quat.Q {
	if t <= s.Time[0] {
		return s.Pose[0]
	}
	last := s.Time[len(s.Time)-1]
	if t >= last {
		return s.Pose[len(s.Pose)-1]
	}
	k := int(t / s.H)
	if k >= len(s.Time)-1 {
		k = len(s.Time) - 2
	}
	u := (t - s.Time[k]) / s.H
	pa, pb := s.Pose[k], s.Pose[k+1]
	out := make([]quat.Q, len(pa))
	for j := range pa {
		out[j] = quat.Slerp(pa[j], pb[j], u)
	}
	return out
}

// MaxAnalyticD2 返回所有骨骼 |θ″| 的解析最大值（粗扫描 + 邻域细化）。
func MaxAnalyticD2(curves []BoneCurve, T float64) float64 {
	m := 0.0
	const fine = 200000
	for _, c := range curves {
		peak := 0.0
		var tPeak float64
		for k := 0; k <= fine; k++ {
			t := T * float64(k) / fine
			v := math.Abs(c.D2(t))
			if v > peak {
				peak = v
				tPeak = t
			}
		}
		// 邻域细化，把扫描离散误差压到可忽略。
		lo := math.Max(0, tPeak-T/fine*4)
		hi := math.Min(T, tPeak+T/fine*4)
		for k := 0; k <= 1000; k++ {
			t := lo + (hi-lo)*float64(k)/1000
			v := math.Abs(c.D2(t))
			if v > peak {
				peak = v
			}
		}
		if peak > m {
			m = peak
		}
	}
	return m
}

// EstimateD2Scalar 在三帧 t−δ, t, t+δ 上用角度解析值做中心差分。
// 符号：下凸为正、上凸为负（与 θ″ 微积分定义一致）。
func EstimateD2Scalar(c BoneCurve, t, δ float64) float64 {
	return (c.Ang(t+δ) - 2*c.Ang(t) + c.Ang(t-δ)) / (δ * δ)
}

// EstimateD2Quat 是纯数据版本：不使用解析角度，只用相邻三帧姿态，
// 经四元数短弧夹角还原各帧相对参考帧 q0 的带号角后做中心差分
// θ̂″ = (θ2 − 2θ1 + θ0)/δ²（θ0≡0）。
// 符号约定：以参考轴方向的右手螺旋为正；角度取短弧带号角，
// 下凸的角度序列得到正二阶导，与标量版完全一致。
func EstimateD2Quat(axis [3]float64, q0, q1, q2 quat.Q, δ float64) float64 {
	a0 := 0.0
	a1 := signedAngle(axis, q0, q1)
	a2 := signedAngle(axis, q0, q2)
	return (a2 - 2*a1 + a0) / (δ * δ)
}

// signedAngle 返回 q1→q2 相对固定轴的带号短弧角（弧度）。
func signedAngle(axis [3]float64, q1, q2 quat.Q) float64 {
	d := q1.Dot(q2)
	if d < 0 {
		q2 = q2.Neg()
		d = -d
	}
	d = math.Max(-1, math.Min(1, d))
	mag := 2 * math.Acos(d) // 短弧姿态夹角（完整旋转角）∈ [0, π]
	// 旋转轴：相对旋转 q1⁻¹q2 的向量部，与固定轴同向取正号。
	inv := quat.Q{W: q1.W, X: -q1.X, Y: -q1.Y, Z: -q1.Z}
	r := mul(inv, q2)
	n := norm3([3]float64{r.X, r.Y, r.Z})
	if n < 1e-15 {
		return 0
	}
	dot := (r.X*axis[0] + r.Y*axis[1] + r.Z*axis[2]) / (n * norm3(axis))
	if dot < 0 {
		return -mag
	}
	return mag
}

func mul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}

// MaxEstimatedD2 用三帧窗口 δ 在密网格上扫描，返回差分估计的 |θ̂″| 最大值。
func MaxEstimatedD2(curves []BoneCurve, T, δ float64) (float64, [][]float64) {
	grid := int(math.Round(T / δ))
	perBone := make([][]float64, len(curves))
	m := 0.0
	for j, c := range curves {
		peak := 0.0
		row := make([]float64, 0, grid+1)
		for k := 1; k < grid; k++ {
			t := float64(k) * δ
			v := EstimateD2Scalar(c, t, δ)
			row = append(row, v)
			if math.Abs(v) > peak {
				peak = math.Abs(v)
			}
		}
		perBone[j] = row
		if peak > m {
			m = peak
		}
	}
	return m, perBone
}

// MaxEstimatedD2Quat 是纯姿态数据版本（无解析角度参与）。
func MaxEstimatedD2Quat(curves []BoneCurve, T, δ float64) float64 {
	grid := int(math.Round(T / δ))
	m := 0.0
	for _, c := range curves {
		peak := 0.0
		for k := 1; k < grid; k++ {
			t := float64(k) * δ
			q0 := AxisAngle(c.Axis, c.Ang(t-δ))
			q1 := AxisAngle(c.Axis, c.Ang(t))
			q2 := AxisAngle(c.Axis, c.Ang(t+δ))
			v := EstimateD2Quat(c.Axis, q0, q1, q2, δ)
			if math.Abs(v) > peak {
				peak = math.Abs(v)
			}
		}
		if peak > m {
			m = peak
		}
	}
	return m
}

// Result 是一组快照间隔的评测结果。角度单位：度；二阶导单位：弧度/秒²。
type Result struct {
	H              float64 // 快照间隔（秒）
	Rate           float64 // 快照频率（Hz）
	MaxErrDeg      float64 // 密网格实测最大姿态夹角（最大骨）
	MeanErrDeg     float64 // 全骨平均后再对时间取最大
	PredAnalytic   float64 // ⅛h²·M（解析 M），度
	PredEstimated  float64 // ⅛h²·M̂（三帧差分 M̂），度
	HMaxAnalytic   float64 // 由解析 M 反解的最大间隔（秒）
	HMaxEstimated  float64 // 由差分 M̂ 反解的最大间隔（秒）
	PassAnalytic   bool    // 实测 ≤ 容差（以解析界为判定基准列）
	PassEstimated  bool
	WorstBone      int
	WorstT         float64
}

const rad2deg = 180.0 / math.Pi

// Evaluate 在密网格 δ 上评测单组快照间隔 h，容差 tolDeg（度）。
func Evaluate(curves []BoneCurve, T, δ, h, tolDeg, mAnalytic, mEstimate float64) Result {
	snap := TakeSnapshots(curves, T, h)
	grid := int(math.Round(T / δ))
	r := Result{H: h, Rate: 1 / h}
	var sumMax float64
	count := 0
	for k := 1; k < grid; k++ { // 跳过两端：端点误差恒为零
		t := float64(k) * δ
		gt := GroundTruth(curves, t)
		sp := SnapshotPose(snap, t)
		var meanBone float64
		for j := range gt {
			e := quat.Angle(gt[j], sp[j]) * rad2deg
			if e > r.MaxErrDeg {
				r.MaxErrDeg = e
				r.WorstBone = j
				r.WorstT = t
			}
			meanBone += e
		}
		sumMax += meanBone / float64(len(gt))
		count++
	}
	r.MeanErrDeg = sumMax / float64(count)
	r.PredAnalytic = h * h * mAnalytic / 16 * rad2deg
	r.PredEstimated = h * h * mEstimate / 16 * rad2deg
	r.HMaxAnalytic = math.Sqrt(16*(tolDeg/rad2deg) / mAnalytic)
	r.HMaxEstimated = math.Sqrt(16*(tolDeg/rad2deg) / mEstimate)
	r.PassAnalytic = r.MaxErrDeg <= tolDeg
	r.PassEstimated = r.MaxErrDeg <= tolDeg
	return r
}
