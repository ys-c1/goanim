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

func TestRotate(t *testing.T) {
	// 绕 z 轴转 90°，x 轴单位向量应变到 +y。
	q := Q{W: math.Cos(math.Pi / 4), Z: math.Sin(math.Pi / 4)}
	got := q.Rotate([3]float64{1, 0, 0})
	want := [3]float64{0, 1, 0}
	for k := range want {
		if math.Abs(got[k]-want[k]) > 1e-12 {
			t.Fatalf("旋转结果 %v，期望 %v", got, want)
		}
	}
	// 单位四元数不改变向量。
	id := Identity()
	v := [3]float64{0.3, -0.7, 1.2}
	if got := id.Rotate(v); got != v {
		t.Fatalf("单位四元数旋转改变了向量: %v", got)
	}
}

func TestMulComposition(t *testing.T) {
	// 两次 90° 复合应等于一次 180°。
	q90 := Q{W: math.Cos(math.Pi / 4), Z: math.Sin(math.Pi / 4)}
	q180 := q90.Mul(q90)
	want := Q{W: 0, Z: 1}
	for _, pair := range [][2]float64{
		{q180.W, want.W}, {q180.X, want.X}, {q180.Y, want.Y}, {q180.Z, want.Z},
	} {
		if math.Abs(pair[0]-pair[1]) > 1e-12 {
			t.Fatalf("复合旋转 %+v，期望 %+v", q180, want)
		}
	}
}
