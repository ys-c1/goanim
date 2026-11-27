package sign

import (
	"math"
	"testing"

	"goanim/internal/quat"
)

// xKey 构造绕 x 轴转 deg 度的关键帧。
func xKey(deg float64) quat.Q {
	return quat.FromAxisAngle([3]float64{1, 0, 0}, deg*math.Pi/180)
}

func zKey(deg float64) quat.Q {
	return quat.FromAxisAngle([3]float64{0, 0, 1}, deg*math.Pi/180)
}

func approx(a, b, tol float64) bool { return math.Abs(a-b) <= tol }

// 同一姿态的两个符号：旋转任意向量结果一致。
func TestDoubleCoverSamePose(t *testing.T) {
	q := quat.FromAxisAngle([3]float64{0.3, -0.5, 0.8}, 2.1)
	nq := q.Neg()
	for _, v := range [][3]float64{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.2, -0.7, 0.4}} {
		a, b := q.Rotate(v), nq.Rotate(v)
		for k := 0; k < 3; k++ {
			if !approx(a[k], b[k], 1e-12) {
				t.Fatalf("q 与 -q 旋转不一致: %v vs %v", a, b)
			}
		}
	}
	if !quat.SameRotation(q, nq, 1e-12) {
		t.Fatal("q 与 -q 应表示同一姿态")
	}
	if quat.Turn(q, nq) > 1e-6 {
		t.Fatal("同一姿态的最短转角应为 0")
	}
	if !approx(quat.RawTurn(q, nq), 2*math.Pi, 1e-6) {
		t.Fatal("按坐标走 q 到 -q 应为 2π")
	}
}

// 逐帧独立规范化会在相邻帧之间制造符号跳变。
func TestGreedySignFlips(t *testing.T) {
	keys := []quat.Q{xKey(179), xKey(179.5), xKey(180), xKey(180.5), xKey(181)}
	g := Greedy(keys)
	if g.BitsString() == "00000" {
		t.Fatalf("逐帧规范化应在此序列上产生符号跳变, got %s", g.BitsString())
	}
	// 跳变处一段必须是 2π-θ 的长弧。
	long := 0
	for _, s := range g.StepsDeg() {
		if s > 180 {
			long++
		}
	}
	if long == 0 {
		t.Fatal("符号跳变应产生超过 180° 的段")
	}
	// 每段姿态上其实只有 0.5°。
	for i := 0; i+1 < len(keys); i++ {
		if !approx(quat.Turn(keys[i], keys[i+1])*180/math.Pi, 0.5, 1e-6) {
			t.Fatalf("第 %d 段姿态转角应为 0.5°, got %v", i, quat.Turn(keys[i], keys[i+1])*180/math.Pi)
		}
	}
}

// 递推解不劣于贪心，且正确覆盖了被符号跳变抛弃的姿态短弧。
func TestOptimalBeatsGreedy(t *testing.T) {
	cases := [][]quat.Q{
		{xKey(179), xKey(179.5), xKey(180), xKey(180.5), xKey(181)},
		{xKey(175), xKey(180), xKey(185), xKey(180), xKey(175)},
		{zKey(0), zKey(45), zKey(90), zKey(135), zKey(180), zKey(225), zKey(270), zKey(315), zKey(360)},
	}
	for ci, keys := range cases {
		g := Greedy(keys)
		o := Optimal(keys)
		if o.Total > g.Total+1e-9 {
			t.Fatalf("case %d: 递推 %v° 不应大于贪心 %v°", ci, o.TotalDeg(), g.TotalDeg())
		}
		// 最优解在姿态路径上达到理论下界 Σ 短弧角。
		lower := 0.0
		for i := 0; i+1 < len(keys); i++ {
			lower += quat.Turn(keys[i], keys[i+1])
		}
		if !approx(o.Total, lower, 1e-9) {
			t.Fatalf("case %d: 最优总转角 %v 应等于下界 %v", ci, o.Total, lower)
		}
		// 最优符号序列必须沿链传播：不存在负内积的相邻对。
		for i := 0; i+1 < len(o.Sel); i++ {
			if o.Sel[i].Dot(o.Sel[i+1]) < -1e-12 {
				t.Fatalf("case %d: 最优解第 %d 段仍为负内积", ci, i)
			}
		}
		// 沿链传播是同一最优解的另一个来源。
		p := Propagate(keys)
		if !approx(p.Total, o.Total, 1e-9) {
			t.Fatalf("case %d: 传播解 %v 与递推解 %v 不一致", ci, p.Total, o.Total)
		}
	}
}

// 与暴力枚举对照：递推结果等于 2^n 枚举的最小值。
func TestOptimalMatchesBruteForce(t *testing.T) {
	sets := [][]quat.Q{
		{xKey(179), xKey(180), xKey(181)},
		{xKey(10), xKey(200), xKey(30), xKey(220)},
		{zKey(5), zKey(170), zKey(5), zKey(170), zKey(5)},
	}
	for ci, keys := range sets {
		best := math.Inf(1)
		var bestBits []int
		n := len(keys)
		for m := 0; m < 1<<n; m++ {
			bits := make([]int, n)
			for i := 0; i < n; i++ {
				bits[i] = (m >> i) & 1
			}
			c := Path(keys, bits)
			if c.Total < best-1e-12 {
				best, bestBits = c.Total, bits
			}
		}
		got := Optimal(keys)
		if !approx(got.Total, best, 1e-9) {
			t.Fatalf("case %d: 递推 %v ≠ 暴力 %v (bits %v vs %v)", ci, got.Total, best, got.Bits, bestBits)
		}
	}
}

// 贪心不最优的最小反例：单独看每一帧都“合法”，合起来却绕了 360°。
func TestGreedyNotOptimal(t *testing.T) {
	keys := []quat.Q{xKey(170), xKey(176), xKey(181), xKey(186)}
	g := Greedy(keys)
	o := Optimal(keys)
	if !(g.Total > o.Total+math.Pi/2) {
		t.Fatalf("贪心 %v° 应明显大于递推 %v°", g.TotalDeg(), o.TotalDeg())
	}
}

// 存在无法同时满足的边界时，递推仍给出最小代价：环上负内积边为奇数，
// 至少一段必须走长弧，最优值大于姿态下界。
func TestOddNegativeCycleLeftover(t *testing.T) {
	keys := []quat.Q{xKey(10), xKey(190), xKey(20)}
	o := Optimal(keys)
	lower := 0.0
	for i := 0; i+1 < len(keys); i++ {
		lower += quat.Turn(keys[i], keys[i+1])
	}
	if !(o.Total >= lower-1e-9) {
		t.Fatalf("最优 %v 不应低于下界 %v", o.Total, lower)
	}
	// 开链上总有解取到下界：沿链传播符号即可。
	if !approx(o.Total, lower, 1e-9) {
		t.Fatalf("开链最优 %v 应等于下界 %v", o.Total, lower)
	}
}
