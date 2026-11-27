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

func TestAngleMagnitude(t *testing.T) {
	// 单位四元数绕 y 轴转 theta，则与单位四元数的夹角应为 theta。
	for _, deg := range []float64{1, 30, 90, 179} {
		theta := deg * math.Pi / 180
		q := Q{W: math.Cos(theta / 2), Y: math.Sin(theta / 2)}
		if got := Angle(Identity(), q); math.Abs(got-theta) > 1e-12 {
			t.Fatalf("夹角量值错误 deg=%v got=%.12f want=%.12f", deg, got, theta)
		}
	}
}
