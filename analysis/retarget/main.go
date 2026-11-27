// retarget 是重定向层级失配的运动学分析程序，不参与动画内核编译。
//
// 建模：两条到手腕的串行运动链。
//   - 目标链 T：root -> m 节公共脊椎 -> 胸(J，分叉点) -> 手臂链 -> 手腕
//   - 源链 S：root -> m 节公共脊椎 -> Δ 节多出的脊椎 -> 胸(J) -> 同一手臂链 -> 手腕
//
// 重定向约定：公共关节按同一组局部旋转驱动；源链多出的 Δ 节脊椎没有驱动数据，
// 局部旋转取单位四元数（引擎对无输入关节的标准缺省处理）。
// 长度单位为格，每节脊椎长度 l=1。
package main

import (
	"fmt"
	"math"
	"math/rand"
	"strings"
)

// ---------- 三维向量 ----------

type Vec3 struct{ X, Y, Z float64 }

func (a Vec3) Add(b Vec3) Vec3      { return Vec3{a.X + b.X, a.Y + b.Y, a.Z + b.Z} }
func (a Vec3) Sub(b Vec3) Vec3      { return Vec3{a.X - b.X, a.Y - b.Y, a.Z - b.Z} }
func (a Vec3) Scale(s float64) Vec3 { return Vec3{a.X * s, a.Y * s, a.Z * s} }
func (a Vec3) Norm() float64        { return math.Sqrt(a.X*a.X + a.Y*a.Y + a.Z*a.Z) }

// ---------- 旋转矩阵 ----------

type Mat3 [3][3]float64

func Identity() Mat3 {
	return Mat3{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
}

// AxisAngle 用 Rodrigues 公式由单位轴与转角（弧度）构造旋转矩阵。
func AxisAngle(axis Vec3, theta float64) Mat3 {
	n := axis.Norm()
	if n == 0 {
		return Identity()
	}
	x, y, z := axis.X/n, axis.Y/n, axis.Z/n
	c, s := math.Cos(theta), math.Sin(theta)
	c1 := 1 - c
	return Mat3{
		{c + x*x*c1, x*y*c1 - z*s, x*z*c1 + y*s},
		{y*x*c1 + z*s, c + y*y*c1, y*z*c1 - x*s},
		{z*x*c1 - y*s, z*y*c1 + x*s, c + z*z*c1},
	}
}

func (m Mat3) Mul(n Mat3) Mat3 {
	var r Mat3
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			r[i][j] = m[i][0]*n[0][j] + m[i][1]*n[1][j] + m[i][2]*n[2][j]
		}
	}
	return r
}

func (m Mat3) MulVec(v Vec3) Vec3 {
	return Vec3{
		m[0][0]*v.X + m[0][1]*v.Y + m[0][2]*v.Z,
		m[1][0]*v.X + m[1][1]*v.Y + m[1][2]*v.Z,
		m[2][0]*v.X + m[2][1]*v.Y + m[2][2]*v.Z,
	}
}

func (m Mat3) Transpose() Mat3 {
	return Mat3{
		{m[0][0], m[1][0], m[2][0]},
		{m[0][1], m[1][1], m[2][1]},
		{m[0][2], m[1][2], m[2][2]},
	}
}

// ---------- 串行链 FK ----------

type Bone struct {
	Off Vec3 // 父关节坐标系下的局部偏移，单位格
}

// Chain 是一条串行链；rot 为各关节局部旋转，comp 为关节局部平移补偿（缺省零）。
type Chain struct {
	Bones []Bone
	Rot   []Mat3
	Comp  map[int]Vec3
}

// FK 返回末端（最后一节骨骼终点）的世界坐标，以及每个关节的世界位置与世界旋转。
func (c Chain) FK() (Vec3, []Vec3, []Mat3) {
	p := Vec3{}
	R := Identity()
	ps := make([]Vec3, len(c.Bones)+1)
	Rs := make([]Mat3, len(c.Bones)+1)
	ps[0], Rs[0] = p, R
	for i, b := range c.Bones {
		p = p.Add(R.MulVec(b.Off)) // 关节 i+1 的位置
		R = R.Mul(c.Rot[i])        // 关节 i+1 的世界旋转
		if v, ok := c.Comp[i+1]; ok {
			p = p.Add(R.MulVec(v)) // 在关节 i+1 上施加局部平移，影响其全部下游
		}
		ps[i+1], Rs[i+1] = p, R
	}
	return p, ps, Rs
}

// ---------- 骨架构造 ----------

const (
	commonSpine = 2   // 两套骨架共有的脊椎节数 m
	spineLen    = 1.0 // 每节脊椎长度 l，单位格
	poses       = 200 // 随机构型采样数
)

// 分叉点 J 之后的手臂链，两套骨架完全相同。
var armBones = []Bone{
	{Vec3{1.2, 0, 0.3}},  // 锁骨
	{Vec3{0.5, 0, -3.0}}, // 上臂
	{Vec3{0.3, 0, -2.6}}, // 前臂
	{Vec3{0.2, 0, -0.9}}, // 手掌
}

func spineBones(n int) []Bone {
	bs := make([]Bone, n)
	for i := range bs {
		bs[i] = Bone{Vec3{0, 0, spineLen}} // 局部 +Z，每节 1 格
	}
	return bs
}

// buildChains 构造节数差为 delta 的两条链；extraRot 为多出脊椎的局部旋转（缺省单位旋转）。
func buildChains(delta int, matchedRot []Mat3, extraRot []Mat3) (Chain, Chain) {
	tBones := append(spineBones(commonSpine), armBones...)
	sBones := append(spineBones(commonSpine), append(spineBones(delta), armBones...)...)

	tRot := append([]Mat3{}, matchedRot...) // 与骨骼数等长，末端旋转任意
	sRot := make([]Mat3, len(sBones))
	for i := 0; i < commonSpine; i++ {
		sRot[i] = matchedRot[i] // 公共脊椎：同一驱动
	}
	for j := 0; j < delta; j++ {
		sRot[commonSpine+j] = extraRot[j] // 多出脊椎：缺省单位旋转（或锥内随机）
	}
	for k := range armBones {
		sRot[commonSpine+delta+k] = matchedRot[commonSpine+k] // 手臂：同一驱动
	}
	return Chain{Bones: tBones, Rot: tRot}, Chain{Bones: sBones, Rot: sRot, Comp: map[int]Vec3{}}
}

// randomRot 生成转角不超过 alpha 的随机旋转。
func randomRot(rng *rand.Rand, alpha float64) Mat3 {
	axis := Vec3{rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64()}
	theta := (rng.Float64()*2 - 1) * alpha
	return AxisAngle(axis, theta)
}

func stats(xs []float64) (min, mean, max float64) {
	min, max = math.Inf(1), math.Inf(-1)
	sum := 0.0
	for _, x := range xs {
		if x < min {
			min = x
		}
		if x > max {
			max = x
		}
		sum += x
	}
	return min, sum / float64(len(xs)), max
}

func main() {
	rng := rand.New(rand.NewSource(20261128))
	fmt.Println("单位：格；l =", spineLen, "；随机构型数 =", poses)
	fmt.Println(strings.Repeat("=", 72))

	// 每节公共关节给一个小幅随机旋转（两套链共用同一驱动）。
	matchedRot := make([]Mat3, commonSpine+len(armBones))
	for i := range matchedRot {
		matchedRot[i] = randomRot(rng, 0.6)
	}

	for _, delta := range []int{1, 2} {
		extraRot := make([]Mat3, delta)
		for j := range extraRot {
			extraRot[j] = Identity() // 标准缺省：多出关节无驱动，单位旋转
		}

		pre, postJ, postAxis := []float64{}, []float64{}, []float64{}
		var maxCompNorm float64
		for pose := 0; pose < poses; pose++ {
			for i := range matchedRot {
				matchedRot[i] = randomRot(rng, 0.6)
			}
			T, S := buildChains(delta, matchedRot, extraRot)

			wT, _, _ := T.FK()
			wS, psS, rsS := S.FK()
			pre = append(pre, wS.Sub(wT).Norm())

			// 补偿路径 A：在分叉关节 J（第一块手臂骨所在关节）施加 3 自由度局部平移。
			jIdx := commonSpine + delta // J 在 S 链关节数组中的下标
			pJ := psS[jIdx]             // S 中 J 的实际世界位置
			// T 中 J 的位置 = 公共脊椎末端
			_, psT, _ := T.FK()
			pJTarget := psT[commonSpine]
			d := pJ.Sub(pJTarget)                     // 不可约刚性偏移 d（世界系）
			bLocal := rsS[jIdx].Transpose().MulVec(d) // 换到 J 局部系
			S.Comp = map[int]Vec3{jIdx: bLocal.Scale(-1)}
			maxCompNorm = math.Max(maxCompNorm, bLocal.Norm())
			wS2, _, _ := S.FK()
			postJ = append(postJ, wS2.Sub(wT).Norm())

			// 补偿路径 B：每关节仅 1 自由度（沿本骨轴向），在多出脊椎上逐节补 1 格。
			// 取 k=delta 个校正点，验证残差 L(delta,k)=max(0,delta-k)*l。
			comp1 := map[int]Vec3{}
			for k := 0; k < delta; k++ {
				comp1[commonSpine+k+1] = Vec3{0, 0, -spineLen}
			}
			S.Comp = comp1
			wS3, _, _ := S.FK()
			postAxis = append(postAxis, wS3.Sub(wT).Norm())
		}

		// 1 自由度、只用 k=1 个校正点时的残差（验证 delta=2 时残差恰为 1 格）。
		partial := math.NaN()
		if delta == 2 {
			T, S := buildChains(2, matchedRot, extraRot)
			S.Comp = map[int]Vec3{commonSpine + 1: {0, 0, -spineLen}}
			wT, _, _ := T.FK()
			wS, _, _ := S.FK()
			partial = wS.Sub(wT).Norm()
		}

		lo1, mean1, hi1 := stats(pre)
		lo2, mean2, hi2 := stats(postJ)
		lo3, mean3, hi3 := stats(postAxis)
		fmt.Printf("Δ=%d  理论下界 Δl = %d 格\n", delta, delta)
		fmt.Printf("  补前手腕误差        min=%.6f mean=%.6f max=%.6f\n", lo1, mean1, hi1)
		fmt.Printf("  J 点 3DOF 平移补后  min=%.3e mean=%.3e max=%.3e（补偿量|b|=%.6f 格）\n",
			lo2, mean2, hi2, maxCompNorm)
		fmt.Printf("  轴向 1DOF×%d 补后    min=%.6f mean=%.6f max=%.6f\n", delta, lo3, mean3, hi3)
		if delta == 2 {
			fmt.Printf("  轴向 1DOF×1 补后    残差=%.6f（即 L(2,1)=max(0,2-1)*l=1 格）\n", partial)
		}
		fmt.Println(strings.Repeat("-", 72))
	}

	// ---------- 锥角下界验证：多出关节允许在半角 α 内旋转 ----------
	const alpha = math.Pi / 6 // 30°
	fmt.Printf("锥角约束 α=%.0f° 下，刚性偏移 |d| 的下界 Δl·cos(Δα) 验证\n", alpha*180/math.Pi)
	for _, delta := range []int{1, 2} {
		matched := make([]Mat3, commonSpine+len(armBones))
		for i := range matched {
			matched[i] = Identity() // 隔离多出关节的影响
		}
		bound := float64(delta) * spineLen * math.Cos(float64(delta)*alpha)
		minD := math.Inf(1)
		for n := 0; n < 10000; n++ {
			extra := make([]Mat3, delta)
			for j := range extra {
				extra[j] = randomRot(rng, alpha)
			}
			T, S := buildChains(delta, matched, extra)
			_, psT, _ := T.FK()
			_, psS, _ := S.FK()
			d := psS[commonSpine+delta].Sub(psT[commonSpine]).Norm()
			minD = math.Min(minD, d)
		}
		fmt.Printf("  Δ=%d  下界=%.6f  1e4 次采样最小 |d|=%.6f  满足=%v\n",
			delta, bound, minD, minD >= bound-1e-12)
	}
	fmt.Println(strings.Repeat("-", 72))

	// ---------- 退化情形：无约束 180° 对折可让 inf|d|=0，说明正下界依赖约束约定 ----------
	matched := make([]Mat3, commonSpine+len(armBones))
	for i := range matched {
		matched[i] = Identity()
	}
	fold := []Mat3{AxisAngle(Vec3{1, 0, 0}, math.Pi), AxisAngle(Vec3{1, 0, 0}, math.Pi)}
	T2, S2 := buildChains(2, matched, fold)
	_, psT2, _ := T2.FK()
	_, psS2, _ := S2.FK()
	fmt.Printf("退化对照：Δ=2 且多出关节各转 180°，|d|=%.6f（链对折自交，inf 可达 0，故正下界须以缺省约定/锥角为前提）\n",
		psS2[commonSpine+2].Sub(psT2[commonSpine]).Norm())
}
