package lod

import (
	"math"

	"goanim/internal/quat"
)

// rotate 用单位四元数 q 旋转向量 v（q v q^-1）。
func rotate(q quat.Q, v [3]float64) [3]float64 {
	// u = 向量部分，s = 标量部分
	ux, uy, uz := q.X, q.Y, q.Z
	s := q.W
	// u × v
	cx := uy*v[2] - uz*v[1]
	cy := uz*v[0] - ux*v[2]
	cz := ux*v[1] - uy*v[0]
	// u·v
	dot := ux*v[0] + uy*v[1] + uz*v[2]
	// v' = 2(u·v)u + (s²-|u|²)v + 2s(u×v)，单位四元数下 s²+|u|²=1
	k2dot := 2 * dot
	k2s := 2 * s
	ss := s*s - (ux*ux + uy*uy + uz*uz)
	return [3]float64{
		k2dot*ux + ss*v[0] + k2s*cx,
		k2dot*uy + ss*v[1] + k2s*cy,
		k2dot*uz + ss*v[2] + k2s*cz,
	}
}

// Joint 是 FK 解出的一个关节世界坐标。
type Joint struct {
	Pos [3]float64
}

// ForwardKinematics 沿一条骨骼链累积局部旋转。
// rots[j] 是第 j 根骨骼的局部旋转，boneLen 是每根骨骼长度；
// 根固定在 root，初始骨骼方向沿 +Y，返回各关节（含根）世界坐标。
func ForwardKinematics(root [3]float64, rots []quat.Q, boneLen float64) []Joint {
	joints := make([]Joint, len(rots)+1)
	joints[0] = Joint{Pos: root}
	pos := root
	// 累积世界旋转：局部旋转在父空间内，逐级左乘
	world := make([]quat.Q, len(rots))
	acc := quat.Identity()
	for j := range rots {
		acc = mul(acc, rots[j])
		world[j] = acc
		dir := rotate(acc, [3]float64{0, boneLen, 0})
		pos = [3]float64{pos[0] + dir[0], pos[1] + dir[1], pos[2] + dir[2]}
		joints[j+1] = Joint{Pos: pos}
	}
	return joints
}

// mul 四元数乘法 a*b（Hamilton 积）。
func mul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}.Normalize()
}

// WorldToCamera 把世界坐标点平移到相机空间：相机位于 (0, camY, d)，
// 朝 -Z 看向原点方向的角色，角色根在 (0, rootY, 0)。
// 相机与角色根等高，视线水平，保证骨骼链相对主光线有真实的离轴量。
func WorldToCamera(p [3]float64, camY, d float64) [3]float64 {
	return [3]float64{p[0], p[1] - camY, p[2] - d}
}

// WorldDisplacement 返回高/低两套关节之间的最大世界空间直线距离。
// 这是与距离、相机无关的纯几何误差量，作为线位移口径解析模型的输入。
func WorldDisplacement(hi, lo []Joint) float64 {
	maxD := 0.0
	for j := range hi {
		dx := hi[j].Pos[0] - lo[j].Pos[0]
		dy := hi[j].Pos[1] - lo[j].Pos[1]
		dz := hi[j].Pos[2] - lo[j].Pos[2]
		if d := math.Sqrt(dx*dx + dy*dy + dz*dz); d > maxD {
			maxD = d
		}
	}
	return maxD
}

// ScreenDisplacement 是近轴投影的一阶屏幕位移（像素），把世界位移
// 显式分解为横向分量与纵深分量。
//
// 相机空间中高/低点为 (x,y,z) 与 (x+dx,y+dy,z+dz)，透视投影
// px = f*x/(-z) 对位移做一阶展开：
//
//	Δpx ≈ f*( -dx/z + x*dz/z² )
//
// 第一项是横向位移 dx 的投影（随 1/d 衰减、乘焦距），
// 第二项是纵深位移 dz 经透视除法产生的辐散项（按 x/d 缩放、不乘焦距）。
// 只用 f*Δ/d 会忽略纵深分量并系统性高估误差。
func (c Camera) ScreenDisplacement(hiCam, loCam [3]float64) (dx, dy float64) {
	f := c.FocalPx()
	// 以高点为展开基点
	x, y, z := hiCam[0], hiCam[1], hiCam[2]
	d := loCam[0] - hiCam[0]
	e := loCam[1] - hiCam[1]
	g := loCam[2] - hiCam[2] // 相机朝 -Z，纵深差
	zinv := 1.0 / z
	dx = f * (-d*zinv + x*g*zinv*zinv)
	dy = f * (-e*zinv + y*g*zinv*zinv)
	return dx, dy
}

// ParaxialPixelError 对所有关节求近轴一阶屏幕位移的最大模长（像素）。
// 与 MeasuredPixelError 共用同一套 FK 与相机几何，唯一差别是这里用
// 一阶线性展开、那里用完整透视除法，因此二者之差即纯投影非线性。
func (c Camera) ParaxialPixelError(hi, lo []Joint, camY, d float64) float64 {
	maxErr := 0.0
	for j := range hi {
		ch := WorldToCamera(hi[j].Pos, camY, d)
		cl := WorldToCamera(lo[j].Pos, camY, d)
		dx, dy := c.ScreenDisplacement(ch, cl)
		if err := math.Hypot(dx, dy); err > maxErr {
			maxErr = err
		}
	}
	return maxErr
}

// ResidualRatio 返回完整透视误差与近轴一阶误差之比，减 1 即相对非线性残差。
// 该比值与焦距（即画幅、视场角）无关：两种投影都乘同一个 f，相除时约掉，
// 只由离轴几何（x/d、Δ/d）决定。距离越近、离轴角越大，残差越大。
func (c Camera) ResidualRatio(hi, lo []Joint, camY, d float64) float64 {
	meas := c.MeasuredPixelError(hi, lo, camY, d)
	para := c.ParaxialPixelError(hi, lo, camY, d)
	if para == 0 {
		return 1
	}
	return meas / para
}

// EnvelopeMeasuredError 在给定距离对多套高/低关节位姿取实测误差的最大值，
// 即整段动画在该距离的最坏包络。
func (c Camera) EnvelopeMeasuredError(poses [][2][]Joint, camY, d float64) float64 {
	m := 0.0
	for _, p := range poses {
		if e := c.MeasuredPixelError(p[0], p[1], camY, d); e > m {
			m = e
		}
	}
	return m
}

// EnvelopeParaxialError 在给定距离对多套位姿取近轴误差的最大值。
func (c Camera) EnvelopeParaxialError(poses [][2][]Joint, camY, d float64) float64 {
	m := 0.0
	for _, p := range poses {
		if e := c.ParaxialPixelError(p[0], p[1], camY, d); e > m {
			m = e
		}
	}
	return m
}

// EnvelopeMeasuredSwitchDistance 在实测误差包络上二分求切换距离。
func (c Camera) EnvelopeMeasuredSwitchDistance(poses [][2][]Joint, camY, tol float64) float64 {
	const (
		dMin = 0.5
		dMax = 1.0e6
	)
	e := func(d float64) float64 { return c.EnvelopeMeasuredError(poses, camY, d) }
	if e(dMin) <= tol {
		return dMin
	}
	if e(dMax) > tol {
		return math.NaN()
	}
	l, r := dMin, dMax
	for i := 0; i < 100; i++ {
		m := (l + r) / 2
		if e(m) > tol {
			l = m
		} else {
			r = m
		}
	}
	return (l + r) / 2
}

// EnvelopeParaxialSwitchDistance 在近轴误差包络上二分求切换距离。
func (c Camera) EnvelopeParaxialSwitchDistance(poses [][2][]Joint, camY, tol float64) float64 {
	const (
		dMin = 0.5
		dMax = 1.0e6
	)
	e := func(d float64) float64 { return c.EnvelopeParaxialError(poses, camY, d) }
	if e(dMin) <= tol {
		return dMin
	}
	if e(dMax) > tol {
		return math.NaN()
	}
	l, r := dMin, dMax
	for i := 0; i < 100; i++ {
		m := (l + r) / 2
		if e(m) > tol {
			l = m
		} else {
			r = m
		}
	}
	return (l + r) / 2
}

// EnvelopeResidualAt 在距离 d 处对所有位姿取最大的实测/近轴残差比减一。
func (c Camera) EnvelopeResidualAt(poses [][2][]Joint, camY, d float64) float64 {
	m := 0.0
	for _, p := range poses {
		if r := c.ResidualRatio(p[0], p[1], camY, d) - 1; r > m {
			m = r
		}
	}
	return m
}

// ParaxialSwitchDistance 在近轴一阶投影误差曲线上二分求切换距离。
// 一阶展开下屏幕误差严格按 1/d 缩放，因此这里的结果等价于
// "d* = f * 某有效横向误差 / tol" 的闭式反解，只是有效误差自动
// 纳入了纵深分量与离轴位置，无需人工挑分量。
func (c Camera) ParaxialSwitchDistance(hi, lo []Joint, camY, tol float64) float64 {
	const (
		dMin = 0.5
		dMax = 1.0e5
	)
	e := func(d float64) float64 { return c.ParaxialPixelError(hi, lo, camY, d) }
	if e(dMin) <= tol {
		return dMin
	}
	if e(dMax) > tol {
		return math.NaN()
	}
	l, r := dMin, dMax
	for i := 0; i < 100; i++ {
		m := (l + r) / 2
		if e(m) > tol {
			l = m
		} else {
			r = m
		}
	}
	return (l + r) / 2
}

// MeasuredPixelError 在距离 d 处对高/低两套关节位置做完整透视投影，
// 返回所有关节投影点的最大屏幕位移（像素）。
// 与 PixelError 的近轴公式不同，这里保留完整透视除法，
// 因此宽视场、大离轴角下的非线性会真实体现。
func (c Camera) MeasuredPixelError(hi, lo []Joint, camY, d float64) float64 {
	maxErr := 0.0
	for j := range hi {
		ch := WorldToCamera(hi[j].Pos, camY, d)
		cl := WorldToCamera(lo[j].Pos, camY, d)
		hx, hy := c.Project(ch[0], ch[1], ch[2])
		lx, ly := c.Project(cl[0], cl[1], cl[2])
		err := math.Hypot(hx-lx, hy-ly)
		if err > maxErr {
			maxErr = err
		}
	}
	return maxErr
}

// MeasuredSwitchDistance 用二分法在实测投影误差曲线上找误差降到 tol
// 对应的距离。单调下降时唯一解。
func (c Camera) MeasuredSwitchDistance(hi, lo []Joint, camY, tol float64) float64 {
	const (
		dMin = 0.5
		dMax = 1.0e5
	)
	lo2 := func(d float64) float64 { return c.MeasuredPixelError(hi, lo, camY, d) }
	if lo2(dMin) <= tol {
		return dMin
	}
	if lo2(dMax) > tol {
		return math.NaN() // 误差始终超阈值
	}
	l, r := dMin, dMax
	for i := 0; i < 100; i++ {
		m := (l + r) / 2
		if lo2(m) > tol {
			l = m
		} else {
			r = m
		}
	}
	return (l + r) / 2
}
