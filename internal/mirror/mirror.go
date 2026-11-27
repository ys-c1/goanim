// Package mirror 实现关于竖直轴（含竖直轴的镜面，法向沿 x）的位姿镜像，
// 并提供父子链手性校验所需的正向运动学、关节夹角与对称点距离度量。
package mirror

import (
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// S 是镜像矩阵 diag(-1,1,1)：关于 y-z 平面（含竖直 y 轴）反射，det S = -1。
//
//go:noinline
func reflect(v [3]float64) [3]float64 {
	return [3]float64{-v[0], v[1], v[2]}
}

// Skeleton 描述一棵骨骼树。Rest 是绑定姿态的局部位移，
// BendAxis 是每个关节在父骨骼局部系中的弯曲参考轴（侧向轴，单位向量），
// OutChild 指定夹角计算使用的子骨骼，-1 表示末端，Pairs 是左右对称关节对。
type Skeleton struct {
	Name      string
	Parent    []int
	Rest      [][3]float64
	BendAxis  [][3]float64
	OutChild  []int
	Pairs     [][2]int
	Knees     [][3]int // (大腿, 小腿, 脚) 三元组，顺序与左右腿对应
	JointName []string
}

// Reflected 返回关于同一镜面反射后的骨架定义：绑定位移与弯曲参考轴均被 S 反射。
// 对镜像后的位姿计算关节夹角时必须使用反射后的骨架，保证参考轴随身体一起翻转。
func (sk Skeleton) Reflected() Skeleton {
	out := sk
	out.Rest = append([][3]float64(nil), sk.Rest...)
	out.BendAxis = append([][3]float64(nil), sk.BendAxis...)
	for i := range out.Rest {
		out.Rest[i] = reflect(out.Rest[i])
		out.BendAxis[i] = reflect(out.BendAxis[i])
	}
	return out
}

// Method 选择镜像方式。
type Method int

const (
	// Naive 只翻转位移横轴、旋转原样保留——这是手性被破坏的错误做法。
	Naive Method = iota
	// Correct 对位移和旋转分别按 S 共轭变换。
	Correct
)

// Mirror 按指定方式镜像一个位姿。
func Mirror(p model.Pose, m Method) model.Pose {
	out := model.NewPose(len(p.Rot))
	for i := range p.Rot {
		out.Pos[i] = reflect(p.Pos[i])
		switch m {
		case Naive:
			out.Rot[i] = p.Rot[i]
		case Correct:
			// S q S^{-1} 在 S=diag(-1,1,1) 下退化为 (w, x, -y, -z)。
			q := p.Rot[i]
			out.Rot[i] = quat.Q{W: q.W, X: q.X, Y: -q.Y, Z: -q.Z}.Normalize()
		}
	}
	return out
}

// FK 计算世界坐标下每个关节的位置与累计旋转。
func FK(p model.Pose, sk Skeleton) ([][3]float64, []quat.Q) {
	n := len(p.Rot)
	pos := make([][3]float64, n)
	rot := make([]quat.Q, n)
	for i := 0; i < n; i++ {
		par := sk.Parent[i]
		if par < 0 {
			rot[i] = p.Rot[i].Normalize()
			pos[i] = p.Pos[i]
			continue
		}
		rot[i] = quat.Mul(rot[par], p.Rot[i]).Normalize()
		pos[i] = add3(pos[par], rot[par].Rotate(p.Pos[i]))
	}
	return pos, rot
}

// JointMetric 是一个关节的夹角度量，单位度。
type JointMetric struct {
	Bone        int
	UnsignedDeg float64 // 相邻骨骼无符号夹角 [0,180]
	SignedDeg   float64 // 绕侧向轴的有符号弯曲角，镜像后应整体变号
}

// JointAngles 计算所有“既有父又有子”的关节的夹角。
func JointAngles(p model.Pose, sk Skeleton) []JointMetric {
	pos, rot := FK(p, sk)
	var out []JointMetric
	for i := range sk.Parent {
		par, child := sk.Parent[i], sk.OutChild[i]
		if par < 0 || child < 0 {
			continue
		}
		a := sub3(pos[i], pos[par])
		b := sub3(pos[child], pos[i])
		na, nb := norm3(a), norm3(b)
		if na == 0 || nb == 0 {
			continue
		}
		dot := (a[0]*b[0] + a[1]*b[1] + a[2]*b[2]) / (na * nb)
		dot = clamp(dot, -1, 1)
		unsigned := math.Acos(dot) * 180 / math.Pi

		// 侧向轴随父骨骼的世界旋转运动；镜像侧该轴同样被 S 反射。
		e := rot[par].Rotate(sk.BendAxis[i])
		cp := cross3(a, b)
		signed := math.Atan2(dot3(cp, e)/(na*nb), dot) * 180 / math.Pi

		out = append(out, JointMetric{Bone: i, UnsignedDeg: unsigned, SignedDeg: signed})
	}
	return out
}

// PairDistances 返回每对左右对称关节之间的欧氏距离。
func PairDistances(pos [][3]float64, sk Skeleton) []float64 {
	d := make([]float64, len(sk.Pairs))
	for k, pair := range sk.Pairs {
		d[k] = norm3(sub3(pos[pair[0]], pos[pair[1]]))
	}
	return d
}

// KneeDir 度量膝关节朝向：在膝关节处，小腿方向在大腿法平面上的侧向（x）分量，
// 单位长度、带符号。零表示膝盖严格在矢状面内；左右腿镜像后期望变号。
// knees 给出 (大腿, 小腿, 脚) 三元组的索引。
func KneeDir(pos [][3]float64, knees [][3]int) []float64 {
	out := make([]float64, len(knees))
	for k, tri := range knees {
		thigh := sub3(pos[tri[1]], pos[tri[0]])
		shin := sub3(pos[tri[2]], pos[tri[1]])
		nt := norm3(thigh)
		if nt == 0 {
			continue
		}
		// 去掉小腿沿大腿方向的分量，再取侧向 x 分量并按大腿长度归一。
		t := scale3(thigh, 1/nt)
		lateral := sub3(shin, scale3(t, dot3(shin, t)))
		out[k] = lateral[0] / nt
	}
	return out
}

// ReflectionResidual 返回 max_i |FK(Mirror(p))_i - S·FK(p)_i|，
// 用于直接检验镜像后的整链世界位姿是否就是原姿态的反射。
func ReflectionResidual(p model.Pose, sk Skeleton, m Method) float64 {
	wantPos, _ := FK(p, sk)
	gotPos, _ := FK(Mirror(p, m), sk)
	maxD := 0.0
	for i := range wantPos {
		if d := norm3(sub3(gotPos[i], reflect(wantPos[i]))); d > maxD {
			maxD = d
		}
	}
	return maxD
}

func add3(a, b [3]float64) [3]float64 {
	return [3]float64{a[0] + b[0], a[1] + b[1], a[2] + b[2]}
}

func sub3(a, b [3]float64) [3]float64 {
	return [3]float64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

func scale3(a [3]float64, s float64) [3]float64 {
	return [3]float64{a[0] * s, a[1] * s, a[2] * s}
}

func dot3(a, b [3]float64) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }

func cross3(a, b [3]float64) [3]float64 {
	return [3]float64{
		a[1]*b[2] - a[2]*b[1],
		a[2]*b[0] - a[0]*b[2],
		a[0]*b[1] - a[1]*b[0],
	}
}

func norm3(a [3]float64) float64 {
	return math.Sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])
}

func clamp(x, lo, hi float64) float64 {
	if x < lo {
		return lo
	}
	if x > hi {
		return hi
	}
	return x
}
