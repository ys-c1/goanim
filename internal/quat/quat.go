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

// AxisAngle 按单位轴 (x,y,z) 与转角（弧度）构造单位四元数。
func AxisAngle(x, y, z float64, angle float64) Q {
	h := angle / 2
	s := math.Sin(h)
	return Q{W: math.Cos(h), X: x * s, Y: y * s, Z: z * s}.Normalize()
}

// Angle 两个四元数夹角（弧度），取短弧。
// 单位四元数的测地距离为 2*acos(|a·b|)；用半角 h=atan2(||a-b||,||a+b||)=acos(|a·b|)/2
// 表达后即 4*atan2(||a-b||,||a+b||)，atan2 形式可避免接近零时的精度损失。
func Angle(a, b Q) float64 {
	dw, dx := a.W-b.W, a.X-b.X
	dy, dz := a.Y-b.Y, a.Z-b.Z
	sw, sx := a.W+b.W, a.X+b.X
	sy, sz := a.Y+b.Y, a.Z+b.Z
	diff := math.Sqrt(dw*dw + dx*dx + dy*dy + dz*dz)
	sum := math.Sqrt(sw*sw + sx*sx + sy*sy + sz*sz)
	return 4 * math.Atan2(diff, sum)
}
