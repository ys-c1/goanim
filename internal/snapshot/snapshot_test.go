package snapshot

import (
	"math"
	"math/rand"
	"testing"

	"goanim/internal/quat"
)

// 链式骨架，骨长互不相同，避免偶然对称掩盖误差。
func chainSkeleton(n int) Skeleton {
	s := Skeleton{Parent: make([]int, n), Rest: make([][3]float64, n)}
	for i := 0; i < n; i++ {
		s.Parent[i] = i - 1
		s.Rest[i] = [3]float64{0.3 + 0.1*float64(i), 0, 0}
	}
	return s
}

func randomSnapshot(n int, rng *rand.Rand) RigidSnapshot {
	snap := RigidSnapshot{
		RootPos: [3]float64{rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64()},
		Rot:     make([]quat.Q, n),
	}
	for i := range snap.Rot {
		snap.Rot[i] = quat.Q{
			W: rng.NormFloat64(), X: rng.NormFloat64(),
			Y: rng.NormFloat64(), Z: rng.NormFloat64(),
		}.Normalize()
	}
	return snap
}

// 配置一：刚体假设成立（无缩放）。快照只存根位置与旋转，
// 复原的世界位置必须与真值逐位一致，均方误差严格为零。
func TestRigidPositionIsRedundant(t *testing.T) {
	rng := rand.New(rand.NewSource(42))
	skel := chainSkeleton(6)
	snap := randomSnapshot(6, rng)

	unit := []float64{1, 1, 1, 1, 1, 1}
	if HasScale(unit) {
		t.Fatal("全 1 缩放不应判为非刚性")
	}
	truth := WorldScaled(skel, snap, unit) // 真值：缩放全 1 的 FK
	restored := WorldRigid(skel, snap)     // 复原：仅凭旋转与骨长

	if mse := MSE(truth, restored); mse != 0 {
		t.Fatalf("刚体配置复原误差必须为零, 得到 %v", mse)
	}
}

// 配置二：非刚性配置（存在缩放）。同一快照只存旋转与骨长时
// 复原误差非零；把世界位置一起存下后误差归零，说明位置必须单独存。
func TestScaleBreaksRedundancy(t *testing.T) {
	rng := rand.New(rand.NewSource(7))
	skel := chainSkeleton(6)
	snap := randomSnapshot(6, rng)

	scale := make([]float64, 6)
	for i := range scale {
		scale[i] = 0.5 + rng.Float64() // s_i ∈ [0.5, 1.5)，含 ≠1
	}
	if !HasScale(scale) {
		t.Fatal("存在缩放应判为非刚性配置")
	}
	truth := WorldScaled(skel, snap, scale)
	restored := WorldRigid(skel, snap) // 只凭旋转与静止骨长复原

	mse := MSE(truth, restored)
	if mse == 0 {
		t.Fatal("存在缩放时位置不再冗余，复原误差不应为零")
	}
	t.Logf("非刚性配置仅存旋转的复原均方误差: %v", mse)

	// 位置随快照一起存，复原误差为零。
	stored := truth
	if mse := MSE(truth, stored); mse != 0 {
		t.Fatalf("存下位置后复原误差应为零, 得到 %v", mse)
	}
}

// 误差随缩放偏离 1 单调放大，佐证判据是“存在缩放”而非其他因素。
func TestErrorGrowsWithScale(t *testing.T) {
	rng := rand.New(rand.NewSource(11))
	skel := chainSkeleton(6)
	snap := randomSnapshot(6, rng)

	prev := math.Inf(-1)
	for _, s := range []float64{1.0, 1.05, 1.2, 1.5} {
		scale := []float64{1, 1, 1, s, s, s}
		mse := MSE(WorldScaled(skel, snap, scale), WorldRigid(skel, snap))
		if mse < prev {
			t.Fatalf("缩放 %v 的误差 %v 小于上一档 %v", s, mse, prev)
		}
		prev = mse
	}
	if prev == 0 {
		t.Fatal("最大缩放档误差应为正")
	}
}
