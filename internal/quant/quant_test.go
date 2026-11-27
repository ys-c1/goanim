package quant

import (
	"math"
	"testing"
)

func profile(n int) []Joint {
	amps := map[int][]float64{
		4: {180, 120, 60, 30},
		8: {180, 150, 120, 90, 60, 45, 30, 15},
	}[n]
	js := make([]Joint, len(amps))
	for i, a := range amps {
		js[i] = Joint{Amp: a}
	}
	return js
}

func TestBitsErrorHalves(t *testing.T) {
	for b := 0; b < 16; b++ {
		e0 := BitsError(180, b+1)
		e1 := BitsError(180, b)
		if math.Abs(e0-180/math.Exp2(float64(b+1))) > 1e-12 {
			t.Fatalf("b=%d 误差不是 180/2^b: %v", b+1, e0)
		}
		if math.Abs(e1-2*e0) > 1e-12 {
			t.Fatalf("b=%d 误差未按位减半: %v vs %v", b, e1, e0)
		}
	}
}

func TestBudgetViolation(t *testing.T) {
	js := profile(4)
	if _, err := AllocateOptimal(js, 3, 1); err == nil {
		t.Fatal("预算少于每关节一位应报错")
	}
	if _, err := AllocateOptimal(js, 32, -1); err == nil {
		t.Fatal("负的最少位数应报错")
	}
	if _, err := AllocateOptimal(nil, 32, 1); err == nil {
		t.Fatal("空档位应报错")
	}
	zero := profile(4)
	zero[2].Amp = 0
	if _, err := AllocateOptimal(zero, 32, 1); err == nil {
		t.Fatal("半量程为零应报错")
	}
}

func checkBudget(t *testing.T, js []Joint, bits []int, budget, minBits int) {
	t.Helper()
	if len(bits) != len(js) {
		t.Fatalf("位数个数 %d != 关节数 %d", len(bits), len(js))
	}
	sum := 0
	for _, b := range bits {
		if b < minBits {
			t.Fatalf("关节位数 %d 低于下限 %d", b, minBits)
		}
		sum += b
	}
	if sum != budget {
		t.Fatalf("位数和 %d != 预算 %d", sum, budget)
	}
}

func TestAllocateOptimalBeatsEqual(t *testing.T) {
	for _, n := range []int{4, 8} {
		for _, budget := range []int{32, 64} {
			js := profile(n)
			opt, err := AllocateOptimal(js, budget, 1)
			if err != nil {
				t.Fatal(err)
			}
			eq, err := AllocateEqual(js, budget, 1)
			if err != nil {
				t.Fatal(err)
			}
			checkBudget(t, js, opt, budget, 1)
			checkBudget(t, js, eq, budget, 1)
			co, _ := Cost(js, opt)
			ce, _ := Cost(js, eq)
			if !(co < ce) {
				t.Fatalf("n=%d B=%d 最优 %v 未优于均分 %v", n, budget, co, ce)
			}
		}
	}
}

func mustOptimal(t *testing.T, js []Joint, budget int) []int {
	t.Helper()
	b, err := AllocateOptimal(js, budget, 1)
	if err != nil {
		t.Fatal(err)
	}
	return b
}

func TestStandardProfilesShiftWithBudget(t *testing.T) {
	// 连续注水律随预算整体平移；本题两档固定档位在 B=32 与 64 上
	// 整数最优也正好每关节多 B/n 位。
	for _, n := range []int{4, 8} {
		js := profile(n)
		o32 := mustOptimal(t, js, 32)
		o64 := mustOptimal(t, js, 64)
		for i := range o32 {
			if o64[i]-o32[i] != 32/n {
				t.Fatalf("n=%d 关节 %d: %d -> %d 不是正好平移 %d 位",
					n, i, o32[i], o64[i], 32/n)
			}
		}
	}
}

func TestOptimalDominatesEqualInMax(t *testing.T) {
	// 均分把位数浪费在小幅度关节，本题档位上最优解的最大单关节误差
	// 也不高于均分。
	for _, n := range []int{4, 8} {
		for _, budget := range []int{32, 64} {
			js := profile(n)
			opt := mustOptimal(t, js, budget)
			eq, _ := AllocateEqual(js, budget, 1)
			maxOpt, maxEq := 0.0, 0.0
			for i := range js {
				if e := BitsError(js[i].Amp, opt[i]); e > maxOpt {
					maxOpt = e
				}
				if e := BitsError(js[i].Amp, eq[i]); e > maxEq {
					maxEq = e
				}
			}
			if maxOpt > maxEq {
				t.Fatalf("n=%d B=%d 最优最大误差 %v 超过均分 %v", n, budget, maxOpt, maxEq)
			}
		}
	}
}

func TestOptimalTotalErrorDropsFourPerBit(t *testing.T) {
	// 每个关节每多一位，平方误差降到四分之一；预算翻倍时每关节约多
	// 得 B/n 位，故最优误差平方和降到约 4^-(B/n)。8 关节 B 由 32 到
	// 64 每关节多 4 位，平方和应降到约 1/256。
	js := profile(8)
	co32, err := Cost(js, mustOptimal(t, js, 32))
	if err != nil {
		t.Fatal(err)
	}
	co64, err := Cost(js, mustOptimal(t, js, 64))
	if err != nil {
		t.Fatal(err)
	}
	want := math.Pow(4, -float64(64-32)/float64(len(js)))
	ratio := co64 / co32
	if math.Abs(ratio-want) > 0.05*want {
		t.Fatalf("平方和比 %v 偏离理论值 %v 超过 5%%", ratio, want)
	}
}

func TestOptimalMatchesBrute(t *testing.T) {
	js := []Joint{{Amp: 180}, {Amp: 60}, {Amp: 20}}
	opt, err := AllocateOptimal(js, 8, 1)
	if err != nil {
		t.Fatal(err)
	}
	want := []int{4, 3, 1}
	for i := range want {
		if opt[i] != want[i] {
			t.Fatalf("得到 %v，期望 %v", opt, want)
		}
	}
}

func TestAllocateMarginalMatchesOptimal(t *testing.T) {
	// 可分离凸的平方代价上，整数注水与动态规划同解。
	for _, n := range []int{4, 8} {
		for _, budget := range []int{32, 64} {
			js := profile(n)
			opt, _ := AllocateOptimal(js, budget, 1)
			marg, err := AllocateMarginal(js, budget, 1)
			if err != nil {
				t.Fatal(err)
			}
			co, _ := Cost(js, opt)
			cm, _ := Cost(js, marg)
			if math.Abs(co-cm) > 1e-12*math.Max(1, co) {
				t.Fatalf("n=%d B=%d 注水 %v (%v) 与 DP %v (%v) 不同", n, budget, marg, cm, opt, co)
			}
		}
	}
}

func TestWaterfillExactBudget(t *testing.T) {
	for _, n := range []int{4, 8} {
		for _, budget := range []int{32, 64} {
			js := profile(n)
			bf, err := Waterfill(js, budget)
			if err != nil {
				t.Fatal(err)
			}
			sum := 0.0
			for _, b := range bf {
				sum += b
			}
			if math.Abs(sum-float64(budget)) > 1e-9 {
				t.Fatalf("n=%d B=%d 连续解位数和 %v != %d", n, budget, sum, budget)
			}
			// 注水律要求各关节误差幅度 A_i 2^-b_i 齐平。
			g, _ := GeometricMean(js)
			want := g * math.Exp2(-float64(budget)/float64(n))
			for i, b := range bf {
				got := js[i].Amp * math.Exp2(-b)
				if math.Abs(got-want) > 1e-9*want {
					t.Fatalf("n=%d B=%d 关节 %d 水位 %v != %v", n, budget, i, got, want)
				}
			}
			if bits := int(math.Floor(bf[0])); bits == 0 {
				t.Log("连续解允许非整数位，整数化见 AllocateOptimal")
			}
		}
	}
}

func TestWaterfillGainAMGM(t *testing.T) {
	// G <= R，故比值 <= 1；半量程全等时取等。
	js := profile(8)
	ratio, err := WaterfillGain(js)
	if err != nil {
		t.Fatal(err)
	}
	if !(ratio > 0 && ratio < 1) {
		t.Fatalf("非均匀档位的比值应在 (0,1)，得到 %v", ratio)
	}
	flat := []Joint{{Amp: 60}, {Amp: 60}, {Amp: 60}}
	r2, _ := WaterfillGain(flat)
	if math.Abs(r2-1) > 1e-12 {
		t.Fatalf("等幅档位比值应为 1，得到 %v", r2)
	}
}

func TestAllocateGridSearch(t *testing.T) {
	// 小规模穷举对照动态规划，确认精确最优。
	js := []Joint{{Amp: 100}, {Amp: 50}, {Amp: 25}, {Amp: 12}}
	budget, minBits := 10, 0
	want, wantCost := make([]int, len(js)), math.MaxFloat64
	var rec func(i, rem int, cur []int)
	rec = func(i, rem int, cur []int) {
		if i == len(js)-1 {
			b := append(append([]int{}, cur...), rem)
			if c, _ := Cost(js, b); c < wantCost {
				wantCost = c
				copy(want, b)
			}
			return
		}
		for x := minBits; x <= rem-minBits*(len(js)-i-1); x++ {
			rec(i+1, rem-x, append(cur, x))
		}
	}
	rec(0, budget, nil)
	got, err := AllocateOptimal(js, budget, minBits)
	if err != nil {
		t.Fatal(err)
	}
	if c, _ := Cost(js, got); math.Abs(c-wantCost) > 1e-12 {
		t.Fatalf("DP 代价 %v != 穷举 %v（%v vs %v）", c, wantCost, got, want)
	}
}
