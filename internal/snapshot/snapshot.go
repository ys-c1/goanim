// Package snapshot 验证姿态快照中世界位置的冗余性：
// 刚体假设下位置可由旋转与骨长经 FK 唯一复原，存在缩放时复原失效。
package snapshot

import (
	"goanim/internal/quat"
)

// Skeleton 是树形骨架：Parent[i] 是骨骼 i 的父，根为 0 且 Parent[0] = -1；
// Rest[i] 是骨骼 i 在父坐标系下的静止偏移，骨长即 |Rest[i]|，恒定不变。
type Skeleton struct {
	Parent []int
	Rest   [][3]float64
}

// RigidSnapshot 是只存根位置与局部旋转的快照，不含世界位置。
type RigidSnapshot struct {
	RootPos [3]float64
	Rot     []quat.Q
}

// HasScale 是冗余失效的判据：存在缩放，即任一骨骼缩放不为 1。
func HasScale(scale []float64) bool {
	for _, s := range scale {
		if s != 1 {
			return true
		}
	}
	return false
}

// WorldRigid 刚体假设下的前向运动学：
// R_i = R_π(i) · q_i，p_i = p_π(i) + R_π(i) ⊗ Rest[i]。
// 位置完全由根位置、局部旋转与静止偏移决定。
func WorldRigid(s Skeleton, snap RigidSnapshot) [][3]float64 {
	n := len(s.Parent)
	pos := make([][3]float64, n)
	rot := make([]quat.Q, n)
	for i := 0; i < n; i++ {
		if s.Parent[i] < 0 {
			rot[i] = snap.Rot[i]
			pos[i] = snap.RootPos
			continue
		}
		p := s.Parent[i]
		rot[i] = quat.Mul(rot[p], snap.Rot[i])
		off := rot[p].Rotate(s.Rest[i])
		pos[i] = [3]float64{pos[p][0] + off[0], pos[p][1] + off[1], pos[p][2] + off[2]}
	}
	return pos
}

// WorldScaled 存在缩放时的前向运动学，累积缩放 S_i = S_π(i)·s_i 作用于静止偏移：
// p_i = p_π(i) + R_π(i) ⊗ (S_π(i)·Rest[i])。
// 此时位置还依赖各骨骼缩放，仅由旋转与骨长无法复原。
func WorldScaled(s Skeleton, snap RigidSnapshot, scale []float64) [][3]float64 {
	n := len(s.Parent)
	pos := make([][3]float64, n)
	rot := make([]quat.Q, n)
	acc := make([]float64, n)
	for i := 0; i < n; i++ {
		if s.Parent[i] < 0 {
			rot[i] = snap.Rot[i]
			pos[i] = snap.RootPos
			acc[i] = scale[i]
			continue
		}
		p := s.Parent[i]
		rot[i] = quat.Mul(rot[p], snap.Rot[i])
		acc[i] = acc[p] * scale[i]
		off := rot[p].Rotate([3]float64{acc[p] * s.Rest[i][0], acc[p] * s.Rest[i][1], acc[p] * s.Rest[i][2]})
		pos[i] = [3]float64{pos[p][0] + off[0], pos[p][1] + off[1], pos[p][2] + off[2]}
	}
	return pos
}

// MSE 世界位置均方误差，(1/n)·Σ|p_i − p̂_i|²。
func MSE(a, b [][3]float64) float64 {
	var sum float64
	for i := range a {
		dx := a[i][0] - b[i][0]
		dy := a[i][1] - b[i][1]
		dz := a[i][2] - b[i][2]
		sum += dx*dx + dy*dy + dz*dz
	}
	return sum / float64(len(a))
}
