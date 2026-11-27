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

func TestRotateKnownAxes(t *testing.T) {
	// 绕 z 轴转 90°：x -> y，y -> -x
	q := Q{W: math.Cos(math.Pi / 4), Z: math.Sin(math.Pi / 4)}
	rx := q.Rotate([3]float64{1, 0, 0})
	if math.Abs(rx[1]-1) > 1e-12 || math.Abs(rx[0]) > 1e-12 || math.Abs(rx[2]) > 1e-12 {
		t.Fatalf("Rz(90) x 应为 y，实际 %v", rx)
	}
	ry := q.Rotate([3]float64{0, 1, 0})
	if math.Abs(ry[0]+1) > 1e-12 {
		t.Fatalf("Rz(90) y 应为 -x，实际 %v", ry)
	}
}

func TestMulAssociativeAndIdentity(t *testing.T) {
	a := Q{W: 1, X: 0.3, Y: -0.2, Z: 0.1}.Normalize()
	b := Q{W: 1, X: -0.1, Y: 0.4, Z: 0.2}.Normalize()
	c := Q{W: 1, X: 0.25, Y: 0.15, Z: -0.3}.Normalize()
	l := Mul(Mul(a, b), c)
	r := Mul(a, Mul(b, c))
	if math.Abs(l.W-r.W)+math.Abs(l.X-r.X)+math.Abs(l.Y-r.Y)+math.Abs(l.Z-r.Z) > 1e-12 {
		t.Fatal("四元数乘法不满足结合律")
	}
	if d := Angle(Mul(a, Identity()), a); d > 1e-12 {
		t.Fatalf("单位元失效: %v", d)
	}
}
