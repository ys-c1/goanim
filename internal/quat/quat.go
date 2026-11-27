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

// Conj 共轭；对单位四元数即逆。
func (q Q) Conj() Q { return Q{W: q.W, X: -q.X, Y: -q.Y, Z: -q.Z} }

// Mul Hamilton 积 q*r：先作用 r 再作用 q，与旋转矩阵复合顺序一致。
func (q Q) Mul(r Q) Q {
	return Q{
		W: q.W*r.W - q.X*r.X - q.Y*r.Y - q.Z*r.Z,
		X: q.W*r.X + q.X*r.W + q.Y*r.Z - q.Z*r.Y,
		Y: q.W*r.Y - q.X*r.Z + q.Y*r.W + q.Z*r.X,
		Z: q.W*r.Z + q.X*r.Y - q.Y*r.X + q.Z*r.W,
	}
}

// FromAxisAngle 由轴（自动归一）与弧度构造四元数；零轴返回单位四元数。
func FromAxisAngle(axis [3]float64, rad float64) Q {
	n := math.Sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2])
	if n == 0 {
		return Identity()
	}
	s := math.Sin(rad / 2)
	return Q{
		W: math.Cos(rad / 2),
		X: axis[0] / n * s,
		Y: axis[1] / n * s,
		Z: axis[2] / n * s,
	}
}

// Exp 从 log 向量（半角·轴）构造旋转，与 Log 互逆。
func Exp(v Q) Q {
	half := math.Sqrt(v.X*v.X + v.Y*v.Y + v.Z*v.Z)
	if half == 0 {
		return Identity()
	}
	return FromAxisAngle([3]float64{v.X, v.Y, v.Z}, 2*half)
}

// Log 取单位元连通分支上的 log：选短弧（W<0 先取反），W≈1 用小角度 asin，
// W≈-1 处仍保留精确旋转轴。返回 (半角·轴, 整角)。
func Log(q Q) (Q, float64) {
	q = q.Normalize()
	if q.W < 0 {
		q = q.Neg()
	}
	v := Q{X: q.X, Y: q.Y, Z: q.Z}
	sv := math.Sqrt(v.X*v.X + v.Y*v.Y + v.Z*v.Z)
	if sv == 0 {
		return Q{}, 0
	}
	var ang float64
	if q.W > 0.9999995 {
		ang = 2 * math.Asin(sv)
	} else {
		ang = 2 * math.Atan2(sv, q.W)
	}
	s := ang / 2 / sv
	return Q{X: v.X * s, Y: v.Y * s, Z: v.Z * s}, ang
}

// Pow 沿单位元连通分支求 q^t = exp(t·log q)；t=0 精确返回单位元。
func Pow(q Q, t float64) Q {
	if t == 0 {
		return Identity()
	}
	v, _ := Log(q)
	return Exp(Q{X: t * v.X, Y: t * v.Y, Z: t * v.Z})
}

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

// Angle 两个四元数夹角（弧度），取短弧，用 atan2 形式避免接近零时的精度损失。
func Angle(a, b Q) float64 {
	dw, dx := a.W-b.W, a.X-b.X
	dy, dz := a.Y-b.Y, a.Z-b.Z
	sw, sx := a.W+b.W, a.X+b.X
	sy, sz := a.Y+b.Y, a.Z+b.Z
	diff := math.Sqrt(dw*dw + dx*dx + dy*dy + dz*dz)
	sum := math.Sqrt(sw*sw + sx*sx + sy*sy + sz*sz)
	return 2 * math.Atan2(diff, sum)
}
