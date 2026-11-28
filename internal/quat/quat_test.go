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

func TestAngleAbsolute(t *testing.T) {
	// 绕 X 轴 90° 的旋转与单位姿态的夹角应为 π/2。
	b := Q{W: math.Cos(math.Pi / 4), X: math.Sin(math.Pi / 4)}
	if got := Angle(b, Identity()); math.Abs(got-math.Pi/2) > 1e-12 {
		t.Fatalf("夹角绝对值错误: got %v, want %v", got, math.Pi/2)
	}
}

func TestAngleSymmetric(t *testing.T) {
	a := Q{W: 1}.Normalize()
	b := Q{W: 1, Y: 0.5}.Normalize()
	if math.Abs(Angle(a, b)-Angle(b, a)) > 1e-12 {
		t.Fatal("夹角不对称")
	}
}
