package main

import (
	"math"
	"math/rand"
	"testing"

	"goanim/internal/quat"
)

// 高精度夹角与内核 quat.Angle 在普通间距与极近间距下都应吻合。
func TestAngleAgreesWithKernel(t *testing.T) {
	rng := rand.New(rand.NewSource(42))
	sa, sb := bqZero(), bqZero()
	for k := 0; k < 1000; k++ {
		a := randRot(rng)
		var b quat.Q
		if k%2 == 0 {
			b = randRot(rng) // 任意两个姿态
		} else {
			// 与 a 极近的姿态：漂移量级的测量场景
			e := math.Ldexp(1, -48) * (rng.Float64()*2 - 1)
			b = qmul(a, quat.Q{W: math.Cos(e), X: math.Sin(e)}.Normalize())
		}
		setBQ(sa, a)
		setBQ(sb, b)
		got := bqAngleDeg(sa, sb)
		want := quat.Angle(a, b) * 180 / math.Pi
		tol := 1e-12
		if math.Abs(got-want) > tol*math.Max(1, math.Abs(want)) {
			t.Fatalf("夹角不一致: big=%.3e kernel=%.3e", got, want)
		}
	}
}

// 高精度归一化在精确算术下 δ=0（256 位残差应远小于 float64 底噪）。
func TestBigNormalizeExact(t *testing.T) {
	rng := rand.New(rand.NewSource(7))
	for k := 0; k < 100; k++ {
		q := randRot(rng)
		scale := math.Ldexp(1, rng.Intn(40)-20) // 10^-6 ~ 10^6 的径向缩放
		q = quat.Q{W: q.W * scale, X: q.X * scale, Y: q.Y * scale, Z: q.Z * scale}
		b := bqZero()
		setBQ(b, q)
		n := bqNorm(b)
		n2, _ := badd(badd(bmul(n.w, n.w), bmul(n.x, n.x)),
			badd(bmul(n.y, n.y), bmul(n.z, n.z))).Float64()
		if math.Abs(n2-1) > 1e-60 {
			t.Fatalf("高精度归一化非单位: |n²-1|=%.2e", math.Abs(n2-1))
		}
	}
}

// float64 归一化对任意非零输入都满足 δ_out ≤ 4u 的底噪界，且大偏差严格收缩。
func TestFloatNormalizeFloorBound(t *testing.T) {
	rng := rand.New(rand.NewSource(99))
	const fourU = 4 * u
	for k := 0; k < 10000; k++ {
		q := randRot(rng)
		scale := 1 + (rng.Float64()*2-1)*0.25 // δ_in 最大约 0.25，远大于底噪
		q = quat.Q{W: q.W * scale, X: q.X * scale, Y: q.Y * scale, Z: q.Z * scale}
		deltaIn := math.Abs(qnorm(q) - 1)
		out := q.Normalize()
		deltaOut := math.Abs(qnorm(out) - 1)
		if deltaOut > fourU {
			t.Fatalf("δ_out=%.2e 超过 4u=%.2e", deltaOut, fourU)
		}
		if deltaIn > fourU && deltaOut >= deltaIn {
			t.Fatalf("大偏差未收缩: δ_in=%.2e δ_out=%.2e", deltaIn, deltaOut)
		}
	}
}
