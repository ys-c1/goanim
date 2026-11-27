// Package reach 把两骨链的可达性从单点推广到整条轨迹。
//
// 肩在原点 O，上骨长 a、下骨长 b。由余弦定理，单个目标点 P
// 可达当且仅当
//
//	|a-b| <= |P| <= a+b,
//
// 即目标落在以 O 为心、内半径 |a-b|、外半径 a+b 的闭圆环内。
// 记整条轨迹到 O 的距离最小/最大值为 dMin/dMax，则
//
//	轨迹全程可达 <=> |a-b| <= dMin 且 a+b >= dMax.
//
// 固定上骨长 a 时，下骨长 b 的可行区间为
//
//	[max(0, dMax-a, a-dMin), a+dMin],
//
// 区间非空当且仅当 a >= (dMax-dMin)/2。圆环的径向宽度是
// 2*min(a,b)，所以轨迹的径向幅度 dMax-dMin 超过 2a 时，
// 任何下骨长都无法补救。
package reach

import (
	"fmt"
	"math"

	"goanim/internal/model"
)

// Vec2 是平面点/向量。
type Vec2 struct {
	X, Y float64
}

// Sub 返回 v-w。
func (v Vec2) Sub(w Vec2) Vec2 { return Vec2{v.X - w.X, v.Y - w.Y} }

// Dot 返回点积。
func (v Vec2) Dot(w Vec2) float64 { return v.X*w.X + v.Y*w.Y }

// Norm 返回模长。
func (v Vec2) Norm() float64 { return math.Hypot(v.X, v.Y) }

// Annulus 返回两骨链可达圆环的内外半径 rIn=|a-b|、rOut=a+b。
//
// rOut 对 a、b 都严格递增。rIn 只在 a=b 的每一侧对单个骨长单调：
// a>b 时随 a 递增、随 b 递减，a<b 时相反；它不是对两骨长度的
// 联合单调函数（沿 a=b 恒为 0）。圆环宽度 rOut-rIn=2*min(a,b)
// 则对 a、b 都单调不减。
func Annulus(a, b float64) (rIn, rOut float64, err error) {
	if a <= 0 || b <= 0 {
		return 0, 0, fmt.Errorf("%w: 骨长必须为正 a=%v b=%v", model.ErrBadOption, a, b)
	}
	return math.Abs(a - b), a + b, nil
}

// Interval 固定上骨长 a，解出下骨长 b 的可行闭区间。
//
// 由 |a-b| <= dMin 得 a-dMin <= b <= a+dMin，由 a+b >= dMax
// 得 b >= dMax-a，再要求 b>0，故下界取三者的最大值。
// ok=false 表示区间为空；此时固定的 a 无解，也不存在任何 b 能补救
// （区间为空等价于 2a < dMax-dMin）。b 还须严格为正，下界为 0 时
// 应理解为 (0, hi]。
func Interval(a, dMin, dMax float64) (lo, hi float64, ok bool) {
	if a <= 0 || dMin < 0 || dMax < dMin {
		return 0, 0, false
	}
	lo = math.Max(0, math.Max(dMax-a, a-dMin))
	hi = a + dMin
	return lo, hi, lo <= hi
}

// Path 是一条参数曲线，参数 u 属于 [0,1]。
type Path interface {
	At(u float64) Vec2
	// Distances 精确返回轨迹到原点的最小/最大距离。
	Distances() (dMin, dMax float64)
	// KeyU 返回端点以及距离极值点的参数，使逐点判定不会漏掉极值。
	KeyU() []float64
}

// Segment 是直线段。
type Segment struct {
	A, B Vec2
}

// At 返回参数 u 处的点。
func (s Segment) At(u float64) Vec2 {
	return Vec2{s.A.X + (s.B.X-s.A.X)*u, s.A.Y + (s.B.Y-s.A.Y)*u}
}

// Distances 精确给出线段到原点的最近/最远距离。
// |P(u)|^2 是 u 的凸二次函数，最大值必在端点，最小值在端点或垂足。
func (s Segment) Distances() (dMin, dMax float64) {
	r0, r1 := s.A.Norm(), s.B.Norm()
	dMin, dMax = math.Min(r0, r1), math.Max(r0, r1)
	d := s.B.Sub(s.A)
	dd := d.Dot(d)
	if dd > 0 {
		u := -s.A.Dot(d) / dd
		if u > 0 && u < 1 {
			dMin = math.Min(dMin, s.At(u).Norm())
		}
	}
	return dMin, dMax
}

// KeyU 返回端点和段内垂足（若有）。
func (s Segment) KeyU() []float64 {
	us := []float64{0, 1}
	d := s.B.Sub(s.A)
	dd := d.Dot(d)
	if dd > 0 {
		u := -s.A.Dot(d) / dd
		if u > 0 && u < 1 {
			us = append(us, u)
		}
	}
	return us
}

// String 便于报告输出。
func (s Segment) String() string {
	return fmt.Sprintf("线段 (%.3f,%.3f)→(%.3f,%.3f)", s.A.X, s.A.Y, s.B.X, s.B.Y)
}

// Arc 是以 C 为心、R 为半径、从 Theta0 扫到 Theta1（弧度）的圆弧，
// 允许反向扫掠，|Theta1-Theta0| <= 2π。
type Arc struct {
	C              Vec2
	R              float64
	Theta0, Theta1 float64
}

// At 返回参数 u 处的点。
func (a Arc) At(u float64) Vec2 {
	return a.atAngle(a.Theta0 + (a.Theta1-a.Theta0)*u)
}

func (a Arc) atAngle(th float64) Vec2 {
	return Vec2{a.C.X + a.R*math.Cos(th), a.C.Y + a.R*math.Sin(th)}
}

// param 把绝对角 th 换算成弧内参数 u；不在弧上时 ok=false。
func (a Arc) param(th float64) (u float64, ok bool) {
	sweep := a.Theta1 - a.Theta0
	if sweep == 0 || math.Abs(sweep) > 2*math.Pi+1e-12 {
		return 0, false
	}
	delta := math.Remainder(th-a.Theta0, 2*math.Pi)
	if sweep > 0 {
		if delta < 0 {
			delta += 2 * math.Pi
		}
		if delta <= sweep+1e-12 {
			return delta / sweep, true
		}
		return 0, false
	}
	if delta > 0 {
		delta -= 2 * math.Pi
	}
	if delta >= sweep-1e-12 {
		return delta / sweep, true
	}
	return 0, false
}

// Distances 精确给出圆弧到原点的最近/最远距离。
// 令 d=|C|、phi=arg C，则 r(θ)^2=d^2+R^2+2dR cos(θ-phi)，
// 极大在 θ=phi（d+R），极小在 θ=phi+π（|d-R|）；只有落在弧内
// 的临界角才参与，否则取端点。圆心在原点时距离恒为 R。
func (a Arc) Distances() (dMin, dMax float64) {
	r0, r1 := a.At(0).Norm(), a.At(1).Norm()
	dMin, dMax = math.Min(r0, r1), math.Max(r0, r1)
	d := a.C.Norm()
	if d == 0 || a.R <= 0 {
		return dMin, dMax
	}
	phi := math.Atan2(a.C.Y, a.C.X)
	if _, ok := a.param(phi); ok {
		dMax = math.Max(dMax, d+a.R)
	}
	if _, ok := a.param(phi + math.Pi); ok {
		dMin = math.Min(dMin, math.Abs(d-a.R))
	}
	return dMin, dMax
}

// KeyU 返回端点和弧内距离临界角对应的参数。
func (a Arc) KeyU() []float64 {
	us := []float64{0, 1}
	d := a.C.Norm()
	if d == 0 || a.R <= 0 {
		return us
	}
	phi := math.Atan2(a.C.Y, a.C.X)
	for _, th := range []float64{phi, phi + math.Pi} {
		if u, ok := a.param(th); ok {
			us = append(us, u)
		}
	}
	return us
}

// String 便于报告输出。
func (a Arc) String() string {
	return fmt.Sprintf("圆弧 心=(%.3f,%.3f) R=%.3f θ=%.1f°→%.1f°",
		a.C.X, a.C.Y, a.R, a.Theta0*180/math.Pi, a.Theta1*180/math.Pi)
}

// Sample 是轨迹上一点的判定结果。
type Sample struct {
	U  float64
	P  Vec2
	R  float64
	OK bool
}

// Scan 在均匀网格和距离极值点处逐点判定。
// 返回的点按 u 升序，并已去重。
func Scan(p Path, a, b float64, n int) ([]Sample, error) {
	if n < 1 {
		return nil, fmt.Errorf("%w: n=%d", model.ErrBadOption, n)
	}
	rIn, rOut, err := Annulus(a, b)
	if err != nil {
		return nil, err
	}
	tol := 1e-9 * math.Max(1, rOut)

	us := make([]float64, 0, n+1+len(p.KeyU()))
	for i := 0; i <= n; i++ {
		us = append(us, float64(i)/float64(n))
	}
	us = append(us, p.KeyU()...)
	sortFloats(us)

	out := make([]Sample, 0, len(us))
	for _, u := range us {
		if len(out) > 0 && math.Abs(u-out[len(out)-1].U) < 1e-12 {
			continue
		}
		q := p.At(u)
		r := q.Norm()
		out = append(out, Sample{U: u, P: q, R: r, OK: r >= rIn-tol && r <= rOut+tol})
	}
	return out, nil
}

// sortFloats 是小规模插入排序，避免为几十个数引入 sort 依赖之外的逻辑。
func sortFloats(xs []float64) {
	for i := 1; i < len(xs); i++ {
		v := xs[i]
		j := i - 1
		for ; j >= 0 && xs[j] > v; j-- {
			xs[j+1] = xs[j]
		}
		xs[j+1] = v
	}
}
