package quat

import "math"

// Turn 返回 Slerp(a,b) 实际走过的最短转角（弧度），即 2*acos(|a·b|) ∈ [0, π]。
// 它不看符号：q 与 -q 是同一姿态，转角相同。
func Turn(a, b Q) float64 {
	d := math.Abs(a.Dot(b))
	if d > 1 {
		d = 1
	}
	// 2*atan2(sin,cos) 在 d 接近 ±1 时比 acos 稳定。
	return 2 * math.Atan2(math.Sqrt(math.Max(0, 1-d*d)), d)
}

// RawTurn 返回两个代表坐标之间的球面角（弧度），值域 [0, 2π]。
// 它保留符号：a 与 -b 之间是 2π-Turn(a,b)，而不是 Turn(a,b)。
//
// 它度量的是“按坐标插值”走过的角：对缩放后归一化的线性插值
// p(t)=(1-t)a+tb，其四元数球面路径长度就是 RawTurn(a,b)
// （d<0 时走的是长底边 2π-θ，而不是 θ）。分段求和就是绕行角。
func RawTurn(a, b Q) float64 {
	d := a.Dot(b)
	if d > 1 {
		d = 1
	}
	if d < -1 {
		d = -1
	}
	return 2 * math.Atan2(math.Sqrt(math.Max(0, 1-d*d)), d)
}

// Rotate 把向量 v 按 q v q* 旋转；q 需为单位四元数。
// q 与 -q 给出完全相同的结果，这正说明二者表示同一姿态。
func (q Q) Rotate(v [3]float64) [3]float64 {
	tx := 2 * (q.Y*v[2] - q.Z*v[1])
	ty := 2 * (q.Z*v[0] - q.X*v[2])
	tz := 2 * (q.X*v[1] - q.Y*v[0])
	return [3]float64{
		v[0] + q.W*tx + (q.Y*tz - q.Z*ty),
		v[1] + q.W*ty + (q.Z*tx - q.X*tz),
		v[2] + q.W*tz + (q.X*ty - q.Y*tx),
	}
}

// FromAxisAngle 由旋转轴与整角（弧度）构造单位四元数。
func FromAxisAngle(axis [3]float64, angle float64) Q {
	n := math.Sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2])
	if n < 1e-12 {
		return Identity()
	}
	h := angle / 2
	s := math.Sin(h) / n
	return Q{W: math.Cos(h), X: axis[0] * s, Y: axis[1] * s, Z: axis[2] * s}
}

// SignsPropagate 沿关键帧链传播符号，返回 0/1 序列（1 表示取反）。
// 首帧取 0；若 keys[i-1] 与 keys[i] 内积为负，则 s[i] 与 s[i-1] 相反。
// 取代表 r[i]=ApplySigns(keys,s)[i] 后相邻内积非负，RawTurn 与 Turn 相等。
func SignsPropagate(keys []Q) []int {
	s := make([]int, len(keys))
	if len(keys) == 0 {
		return s
	}
	for i := 1; i < len(keys); i++ {
		a := keys[i-1]
		if s[i-1] == 1 {
			a = a.Neg()
		}
		b := keys[i]
		s[i] = s[i-1]
		if a.Dot(b) < 0 {
			s[i] = 1 - s[i-1]
		}
	}
	return s
}

// CanonicalSigns 逐键独立取 w>=0 的代表，是常见的“每帧各自规范化”规则：
// 它只看当前帧，不看相邻关系，相邻帧之间可能发生符号跳变。
// 返回 0 表示取 +q，1 表示取 -q。
func CanonicalSigns(keys []Q) []int {
	s := make([]int, len(keys))
	for i, q := range keys {
		if q.W < 0 {
			s[i] = 1
		}
	}
	return s
}

// ApplySigns 按 bits 选代表：bits[i]=1 时取反 keys[i]。
func ApplySigns(keys []Q, bits []int) []Q {
	out := make([]Q, len(keys))
	for i := range keys {
		out[i] = keys[i]
		if i < len(bits) && bits[i] == 1 {
			out[i] = out[i].Neg()
		}
	}
	return out
}

// SameRotation 判断 a、b 是否表示同一姿态，即 a=±b。
func SameRotation(a, b Q, tol float64) bool {
	return math.Abs(math.Abs(a.Dot(b))-1) <= tol
}
