// Package skel 在局部位姿之上提供骨骼层级、局部到世界变换，以及根运动的抽取与复原。
package skel

import (
	"math"

	"goanim/internal/model"
	"goanim/internal/quat"
)

// Skeleton 是骨骼层级，parent[i] 是第 i 根骨骼的父级编号，根的父级为 -1。
type Skeleton struct {
	Parent []int
}

// New 建一个层级，会校验编号合法且只有一个根、无环。
func New(parent []int) (Skeleton, error) {
	root := -1
	for i, p := range parent {
		if p < -1 || p >= len(parent) {
			return Skeleton{}, ErrBadParent
		}
		if p == -1 {
			if root != -1 {
				return Skeleton{}, ErrTwoRoots
			}
			root = i
			continue
		}
		if p >= i {
			return Skeleton{}, ErrBadOrder
		}
	}
	if root == -1 {
		return Skeleton{}, ErrNoRoot
	}
	return Skeleton{Parent: append([]int(nil), parent...)}, nil
}

// Root 返回根骨骼编号。
func (s Skeleton) Root() int {
	for i, p := range s.Parent {
		if p == -1 {
			return i
		}
	}
	return -1
}

// Joint 是一根骨骼的世界变换：世界旋转与世界位置。
type Joint struct {
	Rot quat.Q
	Pos [3]float64
}

// WorldTransforms 把局部位姿沿层级累乘成各骨骼的世界变换。
// 父级先于子级出现（New 已保证 parent[i] < i），可单趟完成。
func (s Skeleton) WorldTransforms(pose model.Pose) []Joint {
	n := len(s.Parent)
	out := make([]Joint, n)
	for i := 0; i < n; i++ {
		p := s.Parent[i]
		if p == -1 {
			// 根的父空间就是世界空间，局部位姿即世界位姿。
			out[i] = Joint{Rot: pose.Rot[i], Pos: pose.Pos[i]}
			continue
		}
		out[i] = Joint{
			Rot: out[p].Rot.Mul(pose.Rot[i]),
			Pos: add(out[p].Pos, out[p].Rot.Rotate(pose.Pos[i])),
		}
	}
	return out
}

// ExtractRootMotion 从位姿中减去根位移 d（世界坐标）。
// 根骨骼的平移按世界坐标改写；子骨骼的局部位姿（旋转与平移）原样保留。
func ExtractRootMotion(pose model.Pose, root int, d [3]float64) model.Pose {
	out := model.Pose{
		Rot: make([]quat.Q, len(pose.Rot)),
		Pos: make([][3]float64, len(pose.Pos)),
	}
	for i := range pose.Rot {
		out.Rot[i] = pose.Rot[i]
		out.Pos[i] = pose.Pos[i]
	}
	out.Pos[root] = sub(pose.Pos[root], d)
	return out
}

// ApplyRootMotion 把根位移 d 逐帧加回，是 ExtractRootMotion 的逆操作。
func ApplyRootMotion(pose model.Pose, root int, d [3]float64) model.Pose {
	return ExtractRootMotion(pose, root, neg(d))
}

// RootDisplacement 返回某帧相对参考帧的根骨骼世界位移。
func RootDisplacement(ref, frame model.Pose, root int) [3]float64 {
	return sub(frame.Pos[root], ref.Pos[root])
}

// PosRMSE 计算两组世界关节位置在指定关节集合上的均方根误差，单位与位置一致。
// joints 为空表示计入全部关节。
func PosRMSE(a, b []Joint, joints []int) float64 {
	if len(joints) == 0 {
		joints = make([]int, len(a))
		for i := range joints {
			joints[i] = i
		}
	}
	var acc float64
	for _, j := range joints {
		d := sub(b[j].Pos, a[j].Pos)
		acc += dot(d, d)
	}
	return math.Sqrt(acc / float64(len(joints)))
}

// MaxAbsDelta 返回两组世界关节位置在指定关节集合上的单坐标最大绝对差，
// 用来区分“严格为零”和仅有浮点舍入。
func MaxAbsDelta(a, b []Joint, joints []int) float64 {
	if len(joints) == 0 {
		joints = make([]int, len(a))
		for i := range joints {
			joints[i] = i
		}
	}
	m := 0.0
	for _, j := range joints {
		for k := 0; k < 3; k++ {
			m = math.Max(m, math.Abs(b[j].Pos[k]-a[j].Pos[k]))
		}
	}
	return m
}

// ChildJoints 返回除根以外的全部关节编号。
func (s Skeleton) ChildJoints() []int {
	out := make([]int, 0, len(s.Parent)-1)
	for i, p := range s.Parent {
		if p != -1 {
			out = append(out, i)
		}
	}
	return out
}

func add(a, b [3]float64) [3]float64 { return [3]float64{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }
func sub(a, b [3]float64) [3]float64 { return [3]float64{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func neg(a [3]float64) [3]float64   { return [3]float64{-a[0], -a[1], -a[2]} }
func dot(a, b [3]float64) float64   { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }

// Norm 返回向量长度。
func Norm(a [3]float64) float64 { return math.Sqrt(dot(a, a)) }
