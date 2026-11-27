// Package lod 分析高/低精度动画在屏幕空间的像素误差，并据此回推 LOD 切换距离。
//
// 误差链路：
//
//	位姿旋转差（世界空间角度 δ，与距离无关）
//	  → 透视投影缩小（屏幕空间张角随距离衰减）
//	  → 像素误差（乘以每弧度像素密度）
//	  → 按允许像素阈值反解切换距离
package lod

import "math"

// Camera 是针孔相机。视场角 FOV 为竖直方向全角（弧度），
// HeightPx 是竖直方向像素数（画幅档位）。
type Camera struct {
	FOV      float64 // 竖直视场角全角，弧度
	HeightPx float64 // 竖直分辨率，像素
}

// FocalPx 返回以像素为单位的焦距 f = (N/2)/tan(F/2)，
// 即每弧度世界张角在屏幕上对应的像素密度系数。
func (c Camera) FocalPx() float64 {
	return c.HeightPx / (2 * math.Tan(c.FOV/2))
}

// AngularPx 把屏幕上的一个小角度（弧度）换算成像素数。
// 近轴小角近似：像素 = 焦距 × 角度。
func (c Camera) AngularPx(theta float64) float64 {
	return c.FocalPx() * theta
}

// Project 把相机空间点（相机朝 -Z 看，点在相机前方 z<0）
// 投影到以画面中心为原点的像素坐标。这是未做近轴近似的完整透视除法，
// 供逐距离实测使用；近轴解析公式只在主光线附近与之等价。
func (c Camera) Project(x, y, z float64) (px, py float64) {
	f := c.FocalPx()
	den := -z
	px = f * x / den
	py = f * y / den
	return px, py
}

// PixelError 是近轴解析模型：世界空间角度误差 theta 在距离 d 处
// 产生的屏幕像素误差。
//
//	eps_px = f * theta / d
//
// d>0、theta>=0 时随 d 严格单调下降（导数 -f*theta/d^2 < 0），
// 体现"投影把角度差缩小"。
func (c Camera) PixelError(theta, d float64) float64 {
	return c.FocalPx() * theta / d
}

// SwitchDistance 按允许的屏幕像素阈值 tol 反解切换距离（角度口径）：
//
//	f*theta/d <= tol  =>  d* = f*theta/tol = N*theta / (2*tan(F/2)*tol)
//
// 可见 d* 与画幅 N 成正比、与 tan(F/2) 成反比（窄视场切得更远）。
func (c Camera) SwitchDistance(theta, tol float64) float64 {
	return c.FocalPx() * theta / tol
}
