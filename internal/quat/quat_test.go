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
	// Slerp 端点经一次归一化，误差在 1e-7 弧度量级。
	if Angle(Slerp(a, b, 0), a) > 1e-7 {
		t.Fatal("起点偏差")
	}
	if Angle(Slerp(a, b, 1), b) > 1e-7 {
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

func TestAngleKnownRotation(t *testing.T) {
	a := Identity()
	for _, deg := range []float64{2, 45, 90, 170} {
		b := AxisAngle([3]float64{0, 0, 1}, deg*math.Pi/180)
		got := Angle(a, b) * 180 / math.Pi
		if math.Abs(got-deg) > 1e-9 {
			t.Fatalf("旋转 %v° 的短弧夹角应为 %v°, got %v°", deg, deg, got)
		}
	}
	// 270° 旋转的短弧夹角应折回 90°。
	b := AxisAngle([3]float64{0, 0, 1}, 270*math.Pi/180)
	if got := Angle(a, b) * 180 / math.Pi; math.Abs(got-90) > 1e-9 {
		t.Fatalf("270° 旋转的短弧夹角应为 90°, got %v°", got)
	}
}
