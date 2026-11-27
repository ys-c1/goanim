package eval

import (
	"testing"

	"goanim/internal/clip"
	"goanim/internal/model"
	"goanim/internal/quat"
)

// TestEnginePathMatchesEval 用生产代码 clip.Eval(linear) 在同一组快照上采样，
// 与本包 SnapshotPose 逐点比对，证明评测走的就是引擎线性插值路径。
func TestEnginePathMatchesEval(t *testing.T) {
	const T, δ, h = 1.0, 1.0 / 120.0, 1.0 / 25.0
	curves := DefaultCurves()
	snap := TakeSnapshots(curves, T, h)

	keys := make([]model.Key, len(snap.Time))
	for k := range snap.Time {
		p := model.NewPose(len(curves))
		p.Rot = snap.Pose[k]
		keys[k] = model.Key{Time: snap.Time[k], Pose: p}
	}
	grid := int(T / δ)
	for k := 1; k < grid; k++ {
		tt := float64(k) * δ
		if tt >= T {
			break
		}
		eng, err := clip.Eval(keys, false, tt, "linear", len(curves))
		if err != nil {
			t.Fatal(err)
		}
		got := SnapshotPose(snap, tt)
		for j := range got {
			if d := quat.Angle(eng.Rot[j], got[j]); d > 1e-12 {
				t.Fatalf("t=%v bone=%d 引擎路径与评测路径偏差 %.2e", tt, j, d)
			}
		}
	}
}
