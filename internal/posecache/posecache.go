// Package posecache 实现按帧号取模的直查姿态缓存。
//
// 缓存共 N 个槽位，第 f 帧只查槽位 f mod N（直接映射，无哈希冲突链、
// 无淘汰队列），因此单次查找是 O(1)，与 N 无关。命中判定用当前姿态与
// 槽内缓存姿态的骨骼平均夹角（度），不超过 ThresholdDeg 即命中。
package posecache

import (
	"fmt"
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// Cache 是按帧号取模的直接映射姿态缓存。
type Cache struct {
	slots        []model.Pose
	valid        []bool
	thresholdDeg float64
}

// New 建一个 entries 个槽位、阈值 thresholdDeg（度）的缓存。
func New(entries int, thresholdDeg float64) (*Cache, error) {
	if entries <= 0 {
		return nil, fmt.Errorf("%w: entries=%d", model.ErrBadOption, entries)
	}
	if thresholdDeg < 0 {
		return nil, fmt.Errorf("%w: thresholdDeg=%v", model.ErrBadOption, thresholdDeg)
	}
	return &Cache{
		slots:        make([]model.Pose, entries),
		valid:        make([]bool, entries),
		thresholdDeg: thresholdDeg,
	}, nil
}

// Entries 返回槽位数。
func (c *Cache) Entries() int { return len(c.slots) }

// PoseAngle 返回两个姿态的骨骼平均夹角（度）。逐骨骼用四元数短弧夹角，
// 取所有骨骼的算术平均作为整姿态的姿态差。
func PoseAngle(a, b model.Pose) float64 {
	n := len(a.Rot)
	if n == 0 || len(b.Rot) != n {
		return math.NaN()
	}
	sum := 0.0
	for i := 0; i < n; i++ {
		sum += quat.Angle(a.Rot[i], b.Rot[i])
	}
	return sum / float64(n) * 180.0 / math.Pi
}

// Lookup 查第 frame 帧：返回是否命中以及当前姿态与槽内缓存的夹角（度）。
// 槽位空（首轮）记未命中；无论命中与否都把当前姿态写回该槽，保证槽内
// 始终是最近一次映射到该槽的帧。槽位在首次写入时按当前骨骼数预分配，
// 之后只拷贝内容，查找路径零堆分配。
func (c *Cache) Lookup(frame int, pose model.Pose) (hit bool, angleDeg float64) {
	idx := frame % len(c.slots)
	if idx < 0 {
		idx += len(c.slots)
	}
	if c.valid[idx] {
		angleDeg = PoseAngle(pose, c.slots[idx])
		hit = angleDeg <= c.thresholdDeg
	}
	if !c.valid[idx] {
		c.slots[idx] = model.NewPose(len(pose.Rot))
		c.valid[idx] = true
	}
	storePose(c.slots[idx], pose)
	return hit, angleDeg
}

// storePose 把 src 的旋转与平移拷进已分配的 dst，不新建底层数组。
func storePose(dst, src model.Pose) {
	for i := range src.Rot {
		dst.Rot[i] = src.Rot[i]
		copy(dst.Pos[i][:], src.Pos[i][:])
	}
}
