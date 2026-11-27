// Package vec3 提供两骨 IK 分析用的三维向量运算。
package vec3

import "math"

// V 是三维向量。
type V struct {
	X, Y, Z float64
}

// Add 向量加法。
func Add(a, b V) V { return V{a.X + b.X, a.Y + b.Y, a.Z + b.Z} }

// Sub 向量减法。
func Sub(a, b V) V { return V{a.X - b.X, a.Y - b.Y, a.Z - b.Z} }

// Scale 数乘。
func Scale(a V, s float64) V { return V{a.X * s, a.Y * s, a.Z * s} }

// Dot 点积。
func Dot(a, b V) float64 { return a.X*b.X + a.Y*b.Y + a.Z*b.Z }

// Cross 叉积。
func Cross(a, b V) V {
	return V{
		a.Y*b.Z - a.Z*b.Y,
		a.Z*b.X - a.X*b.Z,
		a.X*b.Y - a.Y*b.X,
	}
}

// Norm 长度。
func Norm(a V) float64 { return math.Sqrt(Dot(a, a)) }

// Normalize 单位化，零向量返回零向量与 false。
func Normalize(a V) (V, bool) {
	n := Norm(a)
	if n == 0 {
		return V{}, false
	}
	return Scale(a, 1/n), true
}

// AngleDeg 两方向夹角，单位度，范围 [0,180]。
func AngleDeg(a, b V) float64 {
	na, oka := Normalize(a)
	nb, okb := Normalize(b)
	if !oka || !okb {
		return math.NaN()
	}
	c := Dot(na, nb)
	if c > 1 {
		c = 1
	}
	if c < -1 {
		c = -1
	}
	return math.Acos(c) * 180 / math.Pi
}
