// Package traj 定义两骨 IK 分支分析用的两条目标轨迹，并在时间轴上
// 求全部重合条件 d(t)=dmax（伸直）或 d(t)=dmin（对折）的时刻。
package traj

import (
	"math"

	"goanim/internal/vec3"
)

// Trajectory 是一条周期参数化目标轨迹，t∈[0,Period)。
type Trajectory struct {
	Name   string
	Period float64
	At     func(t float64) vec3.V
	Dist2  func(t float64) float64 // 目标到肩关节(原点)的距离平方，供求根
}

// 两条轨迹共用骨骼尺度：上臂 2、前臂 1，故 dmin=1、dmax=3。
const (
	R1 = 2.0
	R2 = 1.0
)

// CenterEllipse：轴向往复椭圆 x=3.4 cos(2πt)，y=0.02 sin(2πt)。
// 长轴振幅 3.4>dmax=3，两个波瓣各进出伸直边界一次（4 个临界点）；
// 最近点 0.02<dmin=1，两波瓣又各进出对折边界一次（4 个临界点）。
// 钳制区内目标方向在最近点附近快速反转，肘部产生可见翻转。
func CenterEllipse() Trajectory {
	d2 := func(t float64) float64 {
		x := 3.4 * math.Cos(2*math.Pi*t)
		y := 0.02 * math.Sin(2*math.Pi*t)
		return x*x + y*y
	}
	return Trajectory{
		Name:   "T1 轴向往复 (3.4cos2πt, 0.02sin2πt)",
		Period: 1,
		At: func(t float64) vec3.V {
			return vec3.V{X: 3.4 * math.Cos(2*math.Pi*t), Y: 0.02 * math.Sin(2*math.Pi*t)}
		},
		Dist2: d2,
	}
}

// ShiftedEllipse：单峰近根往复 x=1.15 cos(πt)，y=0.02 sin(πt)，t∈[0,1]。
// 距离从 1.15 单调下降到 0.02 再回升，全程 <dmax=3 不触伸直边界；
// 每周期仅横截穿越对折边界 dmin=1 两次（进、出各一次），
// 钳制区内目标在肩关节附近换向，产生一次集中的肘部翻转。
func ShiftedEllipse() Trajectory {
	d2 := func(t float64) float64 {
		x := 1.15 * math.Cos(math.Pi*t)
		y := 0.02 * math.Sin(math.Pi*t)
		return x*x + y*y
	}
	return Trajectory{
		Name:   "T2 单峰近根往复 (1.15cosπt, 0.02sinπt)",
		Period: 1,
		At: func(t float64) vec3.V {
			return vec3.V{X: 1.15 * math.Cos(math.Pi*t), Y: 0.02 * math.Sin(math.Pi*t)}
		},
		Dist2: d2,
	}
}

// Kind 标记临界点对应的重合类型。
type Kind string

const (
	KindFullyExtended Kind = "d=dmax=R1+R2 伸直重合"
	KindFoldedBack    Kind = "d=dmin=|R1-R2| 对折重合"
)

// Critical 是一个重合时刻。
type Critical struct {
	T           float64
	Kind        Kind
	Transversal bool // 横截穿越（导数非零），相切点为 false
	Dist        float64
}

// dThreshold 把平方距离与距离阈值的差转成求根函数。
func rootFunc(d2 func(float64) float64, d float64) func(float64) float64 {
	return func(t float64) float64 { return d2(t) - d*d }
}

// FindCriticals 在 [0,period) 上求全部 d(t)=d 的根。
// 先密集扫描找变号括号，二分收敛；再检查扫描格点上的近零相切点
// （相切不变号，不会被变号扫描捕获）。
func FindCriticals(tr Trajectory, d float64, kind Kind, subDiv int) []Critical {
	f := rootFunc(tr.Dist2, d)
	h := tr.Period / float64(subDiv)
	var out []Critical
	// 周期环上的时间距离：t=0 与 t=period 是同一时刻，首尾根不能重复计数。
	pdist := func(a, b float64) float64 {
		x := math.Abs(a - b)
		if x > tr.Period/2 {
			x = tr.Period - x
		}
		return x
	}
	seen := func(t float64) bool {
		for _, c := range out {
			if pdist(c.T, t) < 2*h {
				return true
			}
		}
		return false
	}

	// 变号括号 + 二分。
	for i := 0; i < subDiv; i++ {
		t0 := float64(i) * h
		t1 := float64(i+1) * h
		f0, f1 := f(t0), f(t1)
		if f0*f1 < 0 {
			root := bisect(f, t0, t1)
			root = wrap(root, tr.Period) // 周期边界格的数值误差归一
			if !seen(root) {
				out = append(out, Critical{T: root, Kind: kind, Transversal: true, Dist: math.Sqrt(tr.Dist2(root))})
			}
		}
	}
	// 相切点：每个格子内找 |f| 的近零极小，且两端同号（不变号，
	// 不会被上面的变号扫描捕获）。在极小附近再做一次细分定位。
	tol := 1e-9
	for i := 0; i < subDiv; i++ {
		t0 := float64(i) * h
		t1 := float64(i+1) * h
		f0, f1 := f(t0), f(t1)
		if f0*f1 < 0 {
			continue // 变号根已处理
		}
		// 三次采样定位格子内 |f| 最小点。
		tm, fm := t0, f0
		for k := 1; k <= 4; k++ {
			tt := t0 + (t1-t0)*float64(k)/4
			ft := f(tt)
			if math.Abs(ft) < math.Abs(fm) {
				tm, fm = tt, ft
			}
		}
		if math.Abs(fm) <= tol && !seen(tm) {
			root := wrap(refineTouch(f, tr.Period, tm, h), tr.Period)
			out = append(out, Critical{T: root, Kind: kind, Transversal: false, Dist: math.Sqrt(tr.Dist2(root))})
		}
	}
	return out
}

// refineTouch 在相切点附近用金分式极小搜索精确定位 |f| 的零点。
func refineTouch(f func(float64) float64, period, t, h float64) float64 {
	a, b := math.Max(0, t-h/2), math.Min(period, t+h/2)
	golden := 0.61803398875
	c := b - golden*(b-a)
	d := a + golden*(b-a)
	for math.Abs(b-a) > 1e-13 {
		if math.Abs(f(c)) < math.Abs(f(d)) {
			b = d
		} else {
			a = c
		}
		c = b - golden*(b-a)
		d = a + golden*(b-a)
	}
	return (a + b) / 2
}

func bisect(f func(float64) float64, a, b float64) float64 {
	fa := f(a)
	for i := 0; i < 80; i++ {
		m := (a + b) / 2
		fm := f(m)
		if math.Abs(b-a) < 1e-13 || fm == 0 {
			return m
		}
		if fa*fm < 0 {
			b, _ = m, fm
		} else {
			a, fa = m, fm
		}
	}
	return (a + b) / 2
}

// wrap 把时间归一化到 [0, period)。
func wrap(t, period float64) float64 {
	t = math.Mod(t, period)
	if t < 0 {
		t += period
	}
	if t >= period {
		t -= period
	}
	return t
}

// SortCriticals 按时间升序排序（插入排序，临界点数量很少）。
func SortCriticals(cs []Critical) {
	for i := 1; i < len(cs); i++ {
		for j := i; j > 0 && cs[j-1].T > cs[j].T; j-- {
			cs[j-1], cs[j] = cs[j], cs[j-1]
		}
	}
}
