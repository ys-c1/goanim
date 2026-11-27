// ordercheck 验证「先缩放再旋转」与「先旋转再缩放」的末端位置是否一致，
// 并与交换性判据（缩放各向同性，或旋转轴为主轴且横向两缩放因子相等）逐组比对。
//
// 约定列向量 v：
//
//	先缩放再旋转（RS 序）: v_A = R S v
//	先旋转再缩放（SR 序）: v_B = S R v
//	两者等价  <=>  R S = S R（矩阵交换）
package main

import (
	"fmt"
	"math"
)

type vec3 [3]float64
type mat3 [3]vec3 // 列主序：第 j 列存放在 M[j]，M[i][j] = 行 i 列 j

const eps = 1e-12

// rodrigues 由单位轴 n 与转角 θ 构造旋转矩阵 R = Icosθ + (1-cosθ)nnᵀ + sinθ[n]×。
func rodrigues(n vec3, theta float64) mat3 {
	c, s := math.Cos(theta), math.Sin(theta)
	t := 1 - c
	var R mat3
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			R[j][i] = delta(i, j)*c + t*n[i]*n[j]
		}
	}
	// [n]× 的 (i,j) 元：n×e_j 的第 i 个分量
	cross := func(i, j int) float64 {
		switch {
		case i == j:
			return 0
		case (i+1)%3 == j: // 循环下标 (i,j): (0,2),(1,0),(2,1) 为 +n_k
			return -n[3-i-j]
		default: // (0,1),(1,2),(2,0)
			return n[3-i-j]
		}
	}
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			R[j][i] += s * cross(i, j)
		}
	}
	return R
}

func delta(i, j int) float64 {
	if i == j {
		return 1
	}
	return 0
}

func scaleMat(s vec3) mat3 {
	return mat3{{s[0], 0, 0}, {0, s[1], 0}, {0, 0, s[2]}}
}

func mul(A, B mat3) mat3 {
	var C mat3
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			sum := 0.0
			for k := 0; k < 3; k++ {
				sum += A[k][i] * B[j][k]
			}
			C[j][i] = sum
		}
	}
	return C
}

func apply(M mat3, v vec3) vec3 {
	var out vec3
	for i := 0; i < 3; i++ {
		out[i] = M[0][i]*v[0] + M[1][i]*v[1] + M[2][i]*v[2]
	}
	return out
}

func sub(a, b vec3) vec3 { return vec3{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func norm(v vec3) float64 { return math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) }

func normalize(v vec3) vec3 {
	l := norm(v)
	return vec3{v[0] / l, v[1] / l, v[2] / l}
}

func approx(a, b float64) bool { return math.Abs(a-b) <= eps }

// criterion 实现交换性判据：
// 等价 <=> 缩放各向同性，或（旋转轴与某条主轴重合 且 垂直于轴的两个缩放因子相等）。
func criterion(s vec3, n vec3) (bool, string) {
	isotropic := approx(s[0], s[1]) && approx(s[1], s[2])
	if isotropic {
		return true, "各向同性缩放：S=λI，与任意 R 交换"
	}
	k, amax := -1, 0.0
	for i := 0; i < 3; i++ {
		if a := math.Abs(n[i]); a > amax {
			amax, k = a, i
		}
	}
	axisName := [...]string{"X", "Y", "Z"}
	if amax < 1-eps {
		return false, fmt.Sprintf("各向异性且旋转轴不与任何主轴重合（最大轴向分量 %.6f）", amax)
	}
	i, j := (k+1)%3, (k+2)%3
	if !approx(s[i], s[j]) {
		return false, fmt.Sprintf("旋转轴沿主轴 %s，但横向缩放 s%d=%.4g ≠ s%d=%.4g", axisName[k], i+1, s[i], j+1, s[j])
	}
	return true, fmt.Sprintf("旋转轴沿主轴 %s 且横向两因子相等 s%d=s%d=%.4g", axisName[k], i+1, j+1, s[i])
}

type group struct {
	name      string
	scaleKind string
	s         vec3
	axis      vec3
	theta     float64
	p         vec3
}

func main() {
	p := vec3{1, 1, 1}

	// 显式反例：Rz(90°)，S=diag(2,1,1)，整数可手算。
	fmt.Println("================ 显式反例（精确值可手算）================")
	runCounterexample(p)

	groups := []group{
		{"G1", "各向同性", vec3{2, 2, 2}, vec3{0, 0, 1}, math.Pi / 4, p},
		{"G2", "各向异性·轴沿主轴且横向相等", vec3{3, 3, 4}, vec3{0, 0, 1}, math.Pi / 3, p},
		{"G3", "各向异性·轴不沿主轴", vec3{2, 3, 4}, normalize(vec3{1, 1, 1}), math.Pi / 4, p},
	}

	fmt.Println()
	fmt.Println("================ 三组变换：两种顺序末端位置逐组比对 ================")
	for _, g := range groups {
		R := rodrigues(normalize(g.axis), g.theta)
		S := scaleMat(g.s)
		vRS := apply(mul(R, S), g.p) // 先缩放再旋转
		vSR := apply(mul(S, R), g.p) // 先旋转再缩放
		d := sub(vRS, vSR)
		dn := norm(d)
		numEq := dn <= eps

		critEq, why := criterion(g.s, normalize(g.axis))
		verdict := "等价"
		badAxes := "—"
		if !numEq {
			verdict = "不等价"
			names := [...]string{"X", "Y", "Z"}
			badAxes = ""
			for i := 0; i < 3; i++ {
				if math.Abs(d[i]) > eps {
					if badAxes != "" {
						badAxes += "、"
					}
					badAxes += names[i] + "轴"
				}
			}
		}
		match := "一致"
		if numEq != critEq {
			match = "不一致（异常）"
		}

		fmt.Printf("【%s】%s | S=diag(%g,%g,%g) | 轴%v 转角%.1f°\n",
			g.name, g.scaleKind, g.s[0], g.s[1], g.s[2], g.axis, g.theta*180/math.Pi)
		fmt.Printf("  先缩放再旋转 RS·p = (%.9f, %.9f, %.9f)\n", vRS[0], vRS[1], vRS[2])
		fmt.Printf("  先旋转再缩放 SR·p = (%.9f, %.9f, %.9f)\n", vSR[0], vSR[1], vSR[2])
		fmt.Printf("  分轴差值 Δ = RS·p-SR·p = (%.9f, %.9f, %.9f)\n", d[0], d[1], d[2])
		fmt.Printf("  欧氏距离 ‖Δ‖ = %.9f（一个数）        差值所在轴：%s\n", dn, badAxes)
		fmt.Printf("  数值判定：%s   判据判定：%t（%s）   两者：%s\n\n", verdict, critEq, why, match)
	}
}

func runCounterexample(p vec3) {
	R := rodrigues(vec3{0, 0, 1}, math.Pi/2)
	S := scaleMat(vec3{2, 1, 1})
	vRS := apply(mul(R, S), p)
	vSR := apply(mul(S, R), p)
	d := sub(vRS, vSR)
	fmt.Printf("R = Rz(90°), S = diag(2,1,1), p = (1,1,1)ᵀ\n")
	fmt.Printf("  先缩放再旋转: RS·p = R·(2,1,1) = %v（精确值 (-1,2,1)）\n", vRS)
	fmt.Printf("  先旋转再缩放: SR·p = S·(-1,1,1) = %v（精确值 (-2,1,1)）\n", vSR)
	fmt.Printf("  分轴差值 Δ = %v（精确值 (1,1,0)），欧氏距离 ‖Δ‖ = %.9f（精确值 √2）\n", d, norm(d))
	fmt.Printf("  注意：z 轴本就是 S 的主轴（特征值 1 的特征方向），但 s_x≠s_y，故仍不交换。\n")
}
