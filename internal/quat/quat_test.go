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

func TestDoubleCoverRotate(t *testing.T) {
	q := Q{W: 0.3, X: -0.5, Y: 0.8, Z: 0.2}.Normalize()
	nq := q.Neg()
	v := [3]float64{0.2, -0.7, 0.4}
	a, b := q.Rotate(v), nq.Rotate(v)
	for k := 0; k < 3; k++ {
		if math.Abs(a[k]-b[k]) > 1e-12 {
			t.Fatalf("q 与 -q 旋转不一致: %v vs %v", a, b)
		}
	}
	if !SameRotation(q, nq, 1e-12) {
		t.Fatal("q 与 -q 应表示同一姿态")
	}
	if Turn(q, nq) > 1e-6 {
		t.Fatal("同一姿态的最短转角应为 0")
	}
	if math.Abs(RawTurn(q, nq)-2*math.Pi) > 1e-6 {
		t.Fatal("按坐标从 q 到 -q 应为 2π")
	}
}

func TestSignsPropagateNoFlip(t *testing.T) {
	keys := []Q{
		FromAxisAngle([3]float64{1, 0, 0}, 2.9),
		FromAxisAngle([3]float64{1, 0, 0}, 3.0),
		FromAxisAngle([3]float64{1, 0, 0}, 3.1),
		FromAxisAngle([3]float64{1, 0, 0}, 3.2),
	}
	s := SignsPropagate(keys)
	sel := ApplySigns(keys, s)
	for i := 0; i+1 < len(sel); i++ {
		if sel[i].Dot(sel[i+1]) < 0 {
			t.Fatalf("传播后第 %d 段内积仍为负", i)
		}
	}
	if CanonicalSigns(keys)[0] == CanonicalSigns(keys)[1] {
		t.Log("此序列在 180° 附近，逐帧规范化应出现跳变")
	}
}
