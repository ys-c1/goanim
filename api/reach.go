package api

import (
	"goanim/internal/reach"
)

// 轨迹类型与采样结果的对外别名。
type (
	Vec2        = reach.Vec2
	Segment     = reach.Segment
	Arc         = reach.Arc
	Path        = reach.Path
	ReachSample = reach.Sample
)

// Annulus 返回两骨链可达圆环的内外半径 rIn=|a-b|、rOut=a+b。
func Annulus(a, b float64) (rIn, rOut float64, err error) {
	return reach.Annulus(a, b)
}

// ReachInterval 固定上骨长 a，返回下骨长 b 使整条轨迹可达的闭区间。
// ok=false 表示该 a 下无解（区间为空）。
func ReachInterval(a, dMin, dMax float64) (lo, hi float64, ok bool) {
	return reach.Interval(a, dMin, dMax)
}

// ScanPath 在轨迹上逐点判定，n 为均匀采样段数；距离极值点会自动加入。
func ScanPath(p Path, a, b float64, n int) ([]ReachSample, error) {
	return reach.Scan(p, a, b, n)
}
