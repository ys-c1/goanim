// 两骨 IK 的极向量（pole vector）几何。
//
// 记号：
//
//	S —— 肩关节（链根）世界坐标
//	T —— 目标点（腕/末端）世界坐标
//	E —— 肘关节世界坐标
//	a —— 上臂长 |E-S|，b —— 前臂长 |T-E|
//	n —— 肩→目标连线方向 n = (T-S)/|T-S|
//	P —— 极向量（世界空间方向，锚定在 S；只取方向，长度无关）
package ik

import (
	"fmt"
	"math"

	"goanim/internal/model"
)

// Vec3 是三维向量/点。
type Vec3 struct{ X, Y, Z float64 }

func vadd(a, b Vec3) Vec3  { return Vec3{a.X + b.X, a.Y + b.Y, a.Z + b.Z} }
func vsub(a, b Vec3) Vec3  { return Vec3{a.X - b.X, a.Y - b.Y, a.Z - b.Z} }
func vscale(a Vec3, s float64) Vec3 { return Vec3{a.X * s, a.Y * s, a.Z * s} }
func vdot(a, b Vec3) float64 { return a.X*b.X + a.Y*b.Y + a.Z*b.Z }
func vcross(a, b Vec3) Vec3 {
	return Vec3{
		a.Y*b.Z - a.Z*b.Y,
		a.Z*b.X - a.X*b.Z,
		a.X*b.Y - a.Y*b.X,
	}
}
func vnorm(a Vec3) float64 { return math.Sqrt(vdot(a, a)) }
func vunit(a Vec3) Vec3 {
	n := vnorm(a)
	if n == 0 {
		return Vec3{}
	}
	return vscale(a, 1/n)
}

// ElbowCircle 描述给定目标点后肘关节所在的圆。
//
// 肘点位于过圆心 C、垂直于连线 n 的平面内，半径为 R：
//
//	E(φ) = C + R(cosφ e1 + sinφ e2)
//
// (e1, e2, n) 构成右手正交基；φ 即绕连线 n 的滚动角，
// 约定绕 n 正方向（S→T）看逆时针为正，单位弧度。
type ElbowCircle struct {
	C       Vec3   // 圆心，在连线 ST 上
	R       float64 // 肘圆半径
	N       Vec3   // 连线单位方向（S→T）
	E1, E2  Vec3   // 圆平面内的正交参考基
}

// ElbowGeometry 由肩、目标和两段骨长求肘圆。
// 目标不可达（含完全伸直/对折使半径为 0 的边界）时报错。
func ElbowGeometry(shoulder, target Vec3, upper, lower float64) (ElbowCircle, error) {
	st := vsub(target, shoulder)
	d := vnorm(st)
	if d == 0 {
		return ElbowCircle{}, modelBadOption("肩与目标重合")
	}
	if _, err := TwoBone(upper, lower, d); err != nil {
		return ElbowCircle{}, err
	}
	n := vscale(st, 1/d)

	// 圆心距肩的距离 h 与圆半径 R，由两个球面交线得到：
	// h = (a² − b² + d²)/(2d)，R² = a² − h²
	h := (upper*upper - lower*lower + d*d) / (2 * d)
	r2 := upper*upper - h*h
	if r2 <= 0 {
		return ElbowCircle{}, modelBadOption("肘圆半径为 0：完全伸直或对折，滚动自由度退化")
	}
	r := math.Sqrt(r2)
	c := vadd(shoulder, vscale(n, h))

	// 选一个不与 n 平行的参考轴构造正交基。
	ref := Vec3{0, 0, 1}
	if math.Abs(vdot(n, ref)) > 0.9 {
		ref = Vec3{0, 1, 0}
	}
	e1 := vunit(vsub(ref, vscale(n, vdot(n, ref))))
	e2 := vcross(n, e1) // 右手系：e1 × e2 = n
	return ElbowCircle{C: c, R: r, N: n, E1: e1, E2: e2}, nil
}

// ElbowAt 按滚动角 phi（弧度）取肘点。
func (g ElbowCircle) ElbowAt(phi float64) Vec3 {
	radial := vadd(vscale(g.E1, math.Cos(phi)), vscale(g.E2, math.Sin(phi)))
	return vadd(g.C, vscale(radial, g.R))
}

// RollFromDir 是滚动角的统一反算式：对任一垂直于 n 的方向 d，
//
//	φ = atan2(d·e2, d·e1)
//
// 返回弧度，范围 (-π, π]。sin 与 cos 同时为 0（d 没有垂直于 n
// 的分量）时判定为退化，degenerate 返回 true。
func (g ElbowCircle) RollFromDir(d Vec3) (phi float64, degenerate bool) {
	s := vdot(d, g.E2)
	c := vdot(d, g.E1)
	if s == 0 && c == 0 {
		return math.NaN(), true
	}
	return math.Atan2(s, c), false
}

// RollFromPole 由极向量求滚动角。先剥掉沿连线的分量：
//
//	d = P − (P·n)n
//
// d 为零即 P 与连线平行（退化），否则 φ = atan2(d·e2, d·e1)。
// 平行程度用 |d|/|P| 与 eps 比较；eps 取 0 时只在严格为 0 才判退化。
func (g ElbowCircle) RollFromPole(pole Vec3, eps float64) (phi float64, degenerate bool) {
	pn := vdot(pole, g.N)
	d := vsub(pole, vscale(g.N, pn))
	if vnorm(pole) == 0 {
		return math.NaN(), true
	}
	if vnorm(d)/vnorm(pole) <= eps {
		return math.NaN(), true
	}
	return g.RollFromDir(d)
}

// RollFromElbow 由实际肘点反算滚动角：
//
//	d = E − C（必在圆平面内，理论上垂直于 n）
func (g ElbowCircle) RollFromElbow(elbow Vec3) (phi float64, degenerate bool) {
	d := vsub(elbow, g.C)
	return g.RollFromDir(d)
}

// DegeneracyAngle 报告极向量与连线的夹角（度）。0 或 180 度即平行退化。
func (g ElbowCircle) PoleAngle(pole Vec3) float64 {
	cosA := vdot(vunit(pole), g.N)
	if cosA > 1 {
		cosA = 1
	}
	if cosA < -1 {
		cosA = -1
	}
	return math.Acos(cosA) * 180 / math.Pi
}

// modelBadOption 复用 model 层既有的参数错误。
func modelBadOption(msg string) error {
	return fmt.Errorf("%w: %s", model.ErrBadOption, msg)
}
