package vec3

import (
	"math"
	"testing"
)

func TestCrossAndAngle(t *testing.T) {
	x, y := V{X: 1}, V{Y: 1}
	if Cross(x, y) != (V{Z: 1}) {
		t.Fatal("x×y 应为 +z")
	}
	if got := AngleDeg(x, y); math.Abs(got-90) > 1e-12 {
		t.Fatalf("x 与 y 夹角应为 90°，得到 %v", got)
	}
	if got := AngleDeg(x, V{X: -1}); math.Abs(got-180) > 1e-12 {
		t.Fatalf("反向向量夹角应为 180°，得到 %v", got)
	}
	if _, ok := Normalize(V{}); ok {
		t.Fatal("零向量单位化应返回 false")
	}
	if !math.IsNaN(AngleDeg(V{}, x)) {
		t.Fatal("零向量夹角应为 NaN")
	}
}
