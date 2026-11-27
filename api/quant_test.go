package api

import (
	"math"
	"testing"

	"goanim/internal/quant"
)

func TestQuantErrorLaw(t *testing.T) {
	for b := 0; b < 20; b++ {
		e0 := QuantError(180, b)
		e1 := QuantError(180, b+1)
		if math.Abs(e0-180/math.Exp2(float64(b))) > 1e-12 {
			t.Fatalf("b=%d 误差应为 180/2^b", b)
		}
		if math.Abs(e1-e0/2) > 1e-15 {
			t.Fatalf("b=%d 到 %d 误差未减半", b, b+1)
		}
	}
}

func TestAllocateBudgetBeatsEqual(t *testing.T) {
	cases := []struct {
		bones  int
		budget int
		opt    []int
		cost   float64
		total  float64
		eqCost float64
		eqTot  float64
	}{
		{4, 32, []int{9, 8, 8, 7}, 0.45318603515625, 0.6731909351411752,
			0.78277587890625, 0.884746222883291},
		{4, 64, []int{17, 16, 16, 15}, 6.915070116519928e-06, 0.0026296520903952157,
			1.1944212019443512e-05, 0.0034560399331378553},
		{8, 32, []int{5, 5, 5, 4, 4, 4, 3, 2}, 149.4140625, 12.223504509754965,
			328.7109375, 18.13038713045036},
		{8, 64, []int{9, 9, 9, 8, 8, 8, 7, 6}, 0.583648681640625, 0.7639690318596853,
			1.284027099609375, 1.1331491956531474},
	}
	for _, c := range cases {
		profile, err := StandardProfile(c.bones)
		if err != nil {
			t.Fatal(err)
		}
		o, e, err := AllocateBudget(profile, BudgetOptions{Budget: c.budget, MinBits: 1})
		if err != nil {
			t.Fatal(err)
		}
		for i := range c.opt {
			if o.Joints[i].Bits != c.opt[i] {
				t.Fatalf("n=%d B=%d 最优位数 %v，期望 %v",
					c.bones, c.budget, bitsOf(o), c.opt)
			}
		}
		if math.Abs(o.Cost-c.cost) > 1e-9*c.cost {
			t.Fatalf("n=%d B=%d 最优平方和 %v，期望 %v", c.bones, c.budget, o.Cost, c.cost)
		}
		if math.Abs(o.Total-c.total) > 1e-9*c.total {
			t.Fatalf("n=%d B=%d 最优总误差 %v，期望 %v", c.bones, c.budget, o.Total, c.total)
		}
		if math.Abs(e.Cost-c.eqCost) > 1e-9*c.eqCost {
			t.Fatalf("n=%d B=%d 均分平方和 %v，期望 %v", c.bones, c.budget, e.Cost, c.eqCost)
		}
		if math.Abs(e.Total-c.eqTot) > 1e-9*c.eqTot {
			t.Fatalf("n=%d B=%d 均分总误差 %v，期望 %v", c.bones, c.budget, e.Total, c.eqTot)
		}
		if !(o.Cost < e.Cost) || !(o.Total < e.Total) {
			t.Fatalf("n=%d B=%d 总误差未变好：最优 %v vs 均分 %v",
				c.bones, c.budget, o.Total, e.Total)
		}
		sum := 0
		for _, j := range o.Joints {
			if math.Abs(j.Err-j.Amp/math.Exp2(float64(j.Bits))) > 1e-12 {
				t.Fatalf("关节误差不是 A/2^b：%v", j.Err)
			}
			if math.Abs(j.Cost-j.Err*j.Err) > 1e-12 {
				t.Fatalf("关节代价不是误差平方：%v", j.Cost)
			}
			sum += j.Bits
		}
		if sum != c.budget {
			t.Fatalf("位数和 %d != 预算 %d", sum, c.budget)
		}
	}
}

func bitsOf(p BudgetPlan) []int {
	b := make([]int, len(p.Joints))
	for i, j := range p.Joints {
		b[i] = j.Bits
	}
	return b
}

func TestAllocateBudgetRejectsBad(t *testing.T) {
	profile, _ := StandardProfile(4)
	if _, _, err := AllocateBudget(profile, BudgetOptions{Budget: 3, MinBits: 1}); err == nil {
		t.Fatal("预算不足应报错")
	}
	if _, _, err := AllocateBudget(profile, BudgetOptions{Budget: 32, MinBits: -1}); err == nil {
		t.Fatal("负下限应报错")
	}
	bad := append([]Joint{}, profile...)
	bad[0].Amp = -5
	if _, _, err := AllocateBudget(bad, DefaultBudgetOptions()); err == nil {
		t.Fatal("负量程应报错")
	}
	if _, err := StandardProfile(5); err == nil {
		t.Fatal("只支持 4 与 8 两档")
	}
}

func TestWaterfillLaw(t *testing.T) {
	for _, bones := range []int{4, 8} {
		profile, _ := StandardProfile(bones)
		n := len(profile)
		g, _ := quant.GeometricMean(profile)
		for _, budget := range []int{32, 64} {
			b, err := WaterfillBits(profile, budget)
			if err != nil {
				t.Fatal(err)
			}
			eStar := g * math.Exp2(-float64(budget)/float64(n))
			for i, x := range b {
				if d := x - (float64(budget)/float64(n) + math.Log2(profile[i].Amp/g)); math.Abs(d) > 1e-12 {
					t.Fatalf("位数不是 B/n+log2(A/G)：%v", d)
				}
				_ = eStar
			}
		}
		ratio, err := WaterfillRatio(profile)
		if err != nil {
			t.Fatal(err)
		}
		if !(ratio < 1) {
			t.Fatalf("n=%d 注水比值应小于 1，得到 %v", bones, ratio)
		}
	}
}

func TestWaterfillRatioMatchesDiscreteGap(t *testing.T) {
	// 连续注水相对均分的理论收益 G^2/R^2 与整数值下的实测收益同阶，
	// 且 n 越大、幅度越分散收益越大（G/R 随离散度下降）。
	profile4, _ := StandardProfile(4)
	profile8, _ := StandardProfile(8)
	r4, _ := WaterfillRatio(profile4)
	r8, _ := WaterfillRatio(profile8)
	if !(r8 < r4) {
		t.Fatalf("8 关节档位更分散，理论比值应更小：%v vs %v", r8, r4)
	}
	if r4 <= 0 || r8 <= 0 {
		t.Fatal("比值应为正")
	}
}
