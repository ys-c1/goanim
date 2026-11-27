package posecache

import (
	"math"
	"testing"

	"goanim/internal/model"
	"goanim/internal/quat"
)

func rotatedPose(n int, deg float64) model.Pose {
	p := model.NewPose(n)
	q := quat.AxisAngle([3]float64{0, 0, 1}, deg*math.Pi/180.0)
	for i := range p.Rot {
		p.Rot[i] = q
	}
	return p
}

func TestLookupFirstMissThenHit(t *testing.T) {
	c, err := New(4, 5.0)
	if err != nil {
		t.Fatal(err)
	}
	p0 := model.NewPose(3)
	hit, _ := c.Lookup(0, p0)
	if hit {
		t.Fatal("空槽不应命中")
	}
	// 同槽（帧号对 4 取模相同）、姿态差 2°，阈值 5°，应命中。
	p2 := rotatedPose(3, 2)
	hit, angle := c.Lookup(4, p2)
	if !hit {
		t.Fatalf("2° 差应在 5° 阈值内命中, angle=%v", angle)
	}
	if math.Abs(angle-2) > 1e-9 {
		t.Fatalf("夹角应为 2°, got %v", angle)
	}
	// 姿态差 10° 超过阈值，未命中。
	p10 := rotatedPose(3, 10)
	hit, angle = c.Lookup(8, p10)
	if hit {
		t.Fatalf("10° 差不应在 5° 阈值内命中, angle=%v", angle)
	}
}

func TestLookupModuloSlot(t *testing.T) {
	c, _ := New(2, math.Inf(1))
	p0 := model.NewPose(2)
	c.Lookup(0, p0)
	c.Lookup(1, model.NewPose(2))
	// 帧 2 映射到槽 0，槽 0 里仍是帧 0 的姿态，夹角为 0。
	hit, angle := c.Lookup(2, p0)
	if !hit || angle != 0 {
		t.Fatalf("同槽同姿态应命中且夹角为 0, hit=%v angle=%v", hit, angle)
	}
}

func TestNewRejectsBadArgs(t *testing.T) {
	if _, err := New(0, 1); err == nil {
		t.Fatal("entries=0 应报错")
	}
	if _, err := New(4, -1); err == nil {
		t.Fatal("负阈值应报错")
	}
}

func TestPoseAngleDegrees(t *testing.T) {
	a := model.NewPose(4)
	b := rotatedPose(4, 90)
	if got := PoseAngle(a, b); math.Abs(got-90) > 1e-9 {
		t.Fatalf("90° 旋转的姿态差应为 90°, got %v", got)
	}
}

// BenchmarkLookup1000 与 BenchmarkLookup4000 对比两档条数的单帧查找成本。
// 两者每次操作的指令路径完全相同（一次取模 + 一次角度比较），耗时应基本一致，
// 与条数无关，证明查找是 O(1)。
func BenchmarkLookup1000(b *testing.B) { benchmarkLookup(b, 1000) }
func BenchmarkLookup4000(b *testing.B) { benchmarkLookup(b, 4000) }

func benchmarkLookup(b *testing.B, entries int) {
	c, err := New(entries, 5.0)
	if err != nil {
		b.Fatal(err)
	}
	poses := make([]model.Pose, entries)
	for i := range poses {
		poses[i] = rotatedPose(8, float64(i%10))
	}
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		c.Lookup(i, poses[i%entries])
	}
}
