// Package quat 提供单位四元数运算。
package quat

import "math"

// Q 是四元数 w,x,y,z。
type Q struct {
	W, X, Y, Z float64
}

// Identity 返回单位四元数。
func Identity() Q { return Q{W: 1} }

// Normalize 归一化，零四元数返回单位。
func (q Q) Normalize() Q {
	n := math.Sqrt(q.W*q.W + q.X*q.X + q.Y*q.Y + q.Z*q.Z)
	if n == 0 {
		return Identity()
	}
	return Q{q.W / n, q.X / n, q.Y / n, q.Z / n}
}

// Neg 取反，用于选短弧。
func (q Q) Neg() Q { return Q{-q.W, -q.X, -q.Y, -q.Z} }

// Dot 点积。
func (a Q) Dot(b Q) float64 { return a.W*b.W + a.X*b.X + a.Y*b.Y + a.Z*b.Z }

// Slerp 球面插值，自动选短弧，端点精确。
func Slerp(a, b Q, t float64) Q {
	if t <= 0 {
		return a
	}
	if t >= 1 {
		return b
	}
	d := a.Dot(b)
	if d < 0 {
		b = b.Neg()
		d = -d
	}
	if d > 0.9995 {
		return Q{
			a.W + (b.W-a.W)*t,
			a.X + (b.X-a.X)*t,
			a.Y + (b.Y-a.Y)*t,
			a.Z + (b.Z-a.Z)*t,
		}.Normalize()
	}
	theta := math.Acos(d)
	s := math.Sin(theta)
	return Q{
		(a.W*math.Sin((1-t)*theta) + b.W*math.Sin(t*theta)) / s,
		(a.X*math.Sin((1-t)*theta) + b.X*math.Sin(t*theta)) / s,
		(a.Y*math.Sin((1-t)*theta) + b.Y*math.Sin(t*theta)) / s,
		(a.Z*math.Sin((1-t)*theta) + b.Z*math.Sin(t*theta)) / s,
	}.Normalize()
}

// Angle 两个单位四元数的短弧夹角（弧度），范围 [0, π]。
// 点积 d=dot(a,b)=cos(θ/2)，取绝对值选短弧后 θ=2*acos(|d|)；
// 用 atan2 形式避免 d 接近 1 时的精度损失。
func Angle(a, b Q) float64 {
	d := math.Abs(a.Dot(b))
	if d > 1 {
		d = 1
	}
	return 2 * math.Atan2(math.Sqrt(1-d*d), d)
}

// Mul 哈密顿积，表示先做 a 再做 b 的复合旋转。
func Mul(a, b Q) Q {
	return Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}

// AxisAngle 构造绕单位轴 axis 转 angle（弧度）的四元数。
func AxisAngle(axis [3]float64, angle float64) Q {
	h := angle * 0.5
	s := math.Sin(h)
	return Q{W: math.Cos(h), X: axis[0] * s, Y: axis[1] * s, Z: axis[2] * s}.Normalize()
}
