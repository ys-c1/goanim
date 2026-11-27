package main

import (
	"testing"

	"goanim/internal/traj"
	"goanim/internal/twobone"
	"goanim/internal/vec3"
)

func testChain() twobone.Chain {
	return twobone.Chain{
		Root: vec3.V{}, R1: traj.R1, R2: traj.R2,
		Pole: vec3.V{Z: 1}, Ref: vec3.V{Y: 1},
	}
}

// 解析临界点个数必须等于钳制区间数的两倍（每个区间两个重合端点）。
func TestCriticalIdentity(t *testing.T) {
	chain := testChain()
	for _, tr := range []traj.Trajectory{traj.CenterEllipse(), traj.ShiftedEllipse()} {
		rep := buildReport(chain, tr, 60)
		if !rep.identityOK {
			t.Fatalf("%s: 临界点数 %d != 2×区间数 %d", tr.Name, len(rep.criticals), 2*rep.nIntervals)
		}
		if 2*rep.nIntervals != len(rep.criticals) {
			t.Fatalf("%s: 恒等式被破坏", tr.Name)
		}
		// 每个临界点必须落在两个相邻采样帧之间（或恰好命中一帧）。
		n := len(rep.frames)
		for _, c := range rep.criticals {
			exact := c.T * float64(rep.fps)
			kf := int(exact + 0.5)
			if kf < 0 || kf >= n {
				t.Fatalf("%s: 临界点 t=%v 无对应采样帧", tr.Name, c.T)
			}
		}
	}
}

// 实测翻转帧必须都落在某个钳制区间内（翻转不可能发生在可达区连续段）。
func TestFlipsInsideClampedRegion(t *testing.T) {
	chain := testChain()
	for _, tr := range []traj.Trajectory{traj.CenterEllipse(), traj.ShiftedEllipse()} {
		rep := buildReport(chain, tr, 60)
		for _, fl := range rep.flips {
			a, b := rep.frames[fl.Frame-1], rep.frames[fl.Frame]
			if !a.Clamped && !b.Clamped {
				t.Fatalf("%s: 翻转帧 %d 两侧均可达，与钳制区分析矛盾", tr.Name, fl.Frame)
			}
		}
	}
}
