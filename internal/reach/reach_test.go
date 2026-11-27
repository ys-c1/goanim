package reach

import (
	"math"
	"testing"

	"goanim/internal/ik"
)

// 三组轨迹：直线、以原点为心的圆弧、偏心的圆弧。
func paths() []struct {
	name string
	p    Path
	a    float64 // 该轨迹取用的上骨长
} {
	return []struct {
		name string
		p    Path
		a    float64
	}{
		{"T1 线段", Segment{A: Vec2{2.5, 1.25}, B: Vec2{1.5, 0.75}}, 2},
		{"T2 同轴圆弧", Arc{C: Vec2{0, 0}, R: 4, Theta0: -math.Pi / 2, Theta1: math.Pi / 2}, 2},
		// T3 到肩的最小距离为 0（轨迹过肩），只有 a=b 可行。
		{"T3 偏心圆弧", Arc{C: Vec2{0, 4}, R: 4, Theta0: -math.Pi / 2, Theta1: math.Pi / 2}, 4.5},
	}
}

func TestAnnulus(t *testing.T) {
	rIn, rOut, err := Annulus(3, 1)
	if err != nil {
		t.Fatal(err)
	}
	if rIn != 2 || rOut != 4 {
		t.Fatalf("内/外半径 = %v/%v, 期望 2/4", rIn, rOut)
	}
	if _, _, err := Annulus(0, 1); err == nil {
		t.Fatal("零骨长应报错")
	}
	// 外半径对两骨长度严格递增。
	for _, a := range []float64{0.5, 1, 2} {
		if _, o1, _ := Annulus(a, 1); o1 >= func() float64 { _, o, _ := Annulus(a+0.1, 1); return o }() {
			t.Fatal("外半径未随上骨长递增")
		}
		if _, o1, _ := Annulus(1, a); o1 >= func() float64 { _, o, _ := Annulus(1, a+0.1); return o }() {
			t.Fatal("外半径未随下骨长递增")
		}
	}
}

func TestIntervalMatchesBruteForce(t *testing.T) {
	for _, tc := range paths() {
		dMin, dMax := tc.p.Distances()
		// 用密采样交叉验证解析极值。
		const N = 200000
		sMin, sMax := math.Inf(1), 0.0
		for i := 0; i <= N; i++ {
			r := tc.p.At(float64(i) / N).Norm()
			sMin, sMax = math.Min(sMin, r), math.Max(sMax, r)
		}
		if math.Abs(sMin-dMin) > 1e-4 || math.Abs(sMax-dMax) > 1e-4 {
			t.Fatalf("%s: 解析极值 %v/%v 与采样 %v/%v 不符", tc.name, dMin, dMax, sMin, sMax)
		}

		// 区间内的 (a,b) 必须逐点可达；区间外的 (a,b) 必须存在不可达点。
		a := tc.a
		lo, hi, ok := Interval(a, dMin, dMax)
		if !ok {
			t.Fatalf("%s: a=%v 时区间不应为空", tc.name, a)
		}
		for _, b := range []float64{lo, (lo + hi) / 2, hi} {
			pts, err := Scan(tc.p, a, b, 256)
			if err != nil {
				t.Fatal(err)
			}
			for _, s := range pts {
				if !s.OK {
					t.Fatalf("%s: 区间内 a=%v b=%v 点 %v 判定不可达 r=%v", tc.name, a, b, s.P, s.R)
				}
			}
		}
		for _, b := range []float64{lo - 0.2, hi + 0.2} {
			if b <= 0 {
				continue
			}
			pts, _ := Scan(tc.p, a, b, 256)
			bad := false
			for _, s := range pts {
				if !s.OK {
					bad = true
				}
			}
			if !bad {
				t.Fatalf("%s: 区间外 b=%v 应有不可达点", tc.name, b)
			}
		}
	}
}

func TestIntervalEmpty(t *testing.T) {
	// T3 的径向幅度为 8，a=3 时圆环最多覆盖 2a=6，无解。
	_, dMax := (Arc{C: Vec2{0, 4}, R: 4, Theta0: -math.Pi / 2, Theta1: math.Pi / 2}).Distances()
	dMin := 0.0
	if _, _, ok := Interval(3, dMin, dMax); ok {
		t.Fatal("a=3 时区间应为空")
	}
	if _, _, ok := Interval(4, dMin, dMax); !ok {
		t.Fatal("a=4 时区间应非空")
	}
	// 固定 a 无解时，不存在任何 b：a=0.5 的圆环最多覆盖径向 1，
	// 而轨迹径向跨度 7.2111-6=1.2111。
	if _, _, ok := Interval(0.5, 6, 7.2111); ok {
		t.Fatal("区间应判为空")
	}
	// 区间为空当且仅当 2a < dMax-dMin；等号时 b=a 恰可行。
	if _, _, ok := Interval(1, 7, 9.5); ok {
		t.Fatal("2a=2 < 跨度 2.5 应无解")
	}
	if _, _, ok := Interval(1, 7, 9); !ok {
		t.Fatal("2a=2 = 跨度 2 时应仅有 b=a 一个解")
	}
}

func TestScanMatchesIK(t *testing.T) {
	for _, tc := range paths() {
		pts, err := Scan(tc.p, 1.5, 1.5, 64)
		if err != nil {
			t.Fatal(err)
		}
		for _, s := range pts {
			_, err := ik.TwoBone(1.5, 1.5, s.R)
			if (err == nil) != s.OK {
				t.Fatalf("%s: r=%v 圆环判定=%v 但 IK 报错=%v", tc.name, s.R, s.OK, err)
			}
		}
	}
}

func TestArcDistancesCornerCases(t *testing.T) {
	// 圆心在原点：距离恒为 R。
	dMin, dMax := (Arc{R: 3, Theta0: 0.2, Theta1: 1.7}).Distances()
	if math.Abs(dMin-3) > 1e-12 || math.Abs(dMax-3) > 1e-12 {
		t.Fatalf("同心圆弧距离应恒为 R，得到 %v/%v", dMin, dMax)
	}
	// 近距离临界角不在弧内时，取端点。
	a := Arc{C: Vec2{0, 0.2}, R: 1, Theta0: 0, Theta1: math.Pi / 2}
	if _, dMax = a.Distances(); math.Abs(dMax-math.Hypot(0, 1.2)) > 1e-12 {
		t.Fatalf("最远点应为端点，得到 %v", dMax)
	}
}

func TestScanIncludesExtremePoints(t *testing.T) {
	p := Segment{A: Vec2{-1, 3}, B: Vec2{3, 3}}
	pts, err := Scan(p, 1, 1, 2)
	if err != nil {
		t.Fatal(err)
	}
	found := false
	for _, s := range pts {
		if math.Abs(s.U-0.25) < 1e-12 {
			found = true
			if math.Abs(s.R-3) > 1e-12 {
				t.Fatalf("垂足距离应为 3，得到 %v", s.R)
			}
		}
	}
	if !found {
		t.Fatal("应包含垂足采样点")
	}
}
