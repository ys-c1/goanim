package quat

import (
	"math"
	"testing"
)

func TestSlerpShortArc(t *testing.T) {
	a := Identity()
	b := Q{W: -1, X: -0.3}.Normalize()
	mid := Slerp(a, b, 0.5)
	if Angle(a, mid) > math.Pi/2 {
		t.Fatal("未选短弧")
	}
}

func TestSlerpEndpoints(t *testing.T) {
	a := Identity()
	b := Q{W: 1, X: 0.4}.Normalize()
	if Angle(Slerp(a, b, 0), a) > 1e-9 {
		t.Fatal("起点偏差")
	}
	if Angle(Slerp(a, b, 1), b) > 1e-9 {
		t.Fatal("终点偏差")
	}
}

func TestAngleSymmetric(t *testing.T) {
	a := Q{W: 1}.Normalize()
	b := Q{W: 1, Y: 0.5}.Normalize()
	if math.Abs(Angle(a, b)-Angle(b, a)) > 1e-12 {
		t.Fatal("夹角不对称")
	}
}

func TestMulIsComposition(t *testing.T) {
	// 先绕 X 转 90°、再绕 Z 转 90°，等价于绕 (1,1,1) 转 120°。
	rx := FromAxisAngle([3]float64{1, 0, 0}, math.Pi/2)
	rz := FromAxisAngle([3]float64{0, 0, 1}, math.Pi/2)
	got := rz.Mul(rx)
	want := FromAxisAngle([3]float64{1, 1, 1}, 2*math.Pi/3)
	if Angle(got, want) > 1e-12 {
		t.Fatalf("Mul 复合顺序不符: 偏差 %.3e 弧度", Angle(got, want))
	}
	// 反序应得到不同的旋转（非交换），确保测试有区分度。
	rxrz := rx.Mul(rz)
	if Angle(rxrz, want) < 0.1 {
		t.Fatal("反序结果与正序相同，测试无区分度")
	}
}

func TestPowEndpoints(t *testing.T) {
	q := FromAxisAngle([3]float64{0, 1, 0}, 0.7)
	if Angle(Pow(q, 0), Identity()) > 1e-12 {
		t.Fatal("Pow(q,0) 应为单位元")
	}
	if Angle(Pow(q, 1), q) > 1e-12 {
		t.Fatal("Pow(q,1) 应等于 q")
	}
	if Angle(Pow(q, 0.5).Mul(Pow(q, 0.5)), q) > 1e-12 {
		t.Fatal("Pow(q,0.5) 自乘应等于 q")
	}
	// 半权重角度应恰为全权重的一半。
	if got, want := Angle(Identity(), Pow(q, 0.5)), Angle(Identity(), q)/2; math.Abs(got-want) > 1e-12 {
		t.Fatalf("Pow 角度非线性: %.3e vs %.3e", got, want)
	}
}

func TestLogExpRoundTrip(t *testing.T) {
	for _, d := range []float64{0, 1e-9, 0.3, math.Pi / 2, math.Pi - 1e-6, math.Pi} {
		q := FromAxisAngle([3]float64{0.3, -0.5, 0.8}, d)
		v, _ := Log(q)
		if got := Exp(v); Angle(got, q) > 1e-9 {
			t.Errorf("d=%.9f: Log/Exp 往返偏差 %.3e", d, Angle(got, q))
		}
	}
}
