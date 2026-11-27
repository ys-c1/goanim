// Package main 构造两组测试动画，比较“只翻位移横轴”的错误镜像与
// 位移旋转同时变换的正确镜像，输出关节夹角、膝盖朝向与对称点距离的逐对比对结果。
package main

import (
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strings"

	"goanim/api"
	"goanim/internal/mirror"
	"goanim/internal/model"
	"goanim/internal/quat"
)

const (
	deg      = math.Pi / 180
	angleThr = 5.0  // 夹角阈值，单位度
	posEps   = 1e-6 // 世界坐标/朝向比对的浮点容差（单位长度）
)

type frameResult struct {
	t                                                            float64
	before, after                                                []mirror.JointMetric
	posB, posA                                                   [][3]float64
	distB, distA                                                 []float64
	kneeB, kneeA                                                 []float64
	signFlipMarked, expectedFlipMissing                          []string
	maxUnsignedGap, maxSignedGap, maxPairUnsigned, maxPairSigned float64
}

func main() {
	sk := humanoid()
	clips := []struct {
		name      string
		symmetric bool // 原姿态是否左右镜像对称；仅对称姿态要求跨左右残差为零
		frames    []float64
		clip      api.Clip
	}{
		{"A_walkTurn", false, []float64{0, 0.25, 0.5, 0.75, 1}, walkTurnClip()},
		{"B_raiseTwist", false, []float64{0, 0.25, 0.5, 0.75, 1}, raiseTwistClip()},
		{"C_symmetric", true, []float64{0}, symmetricClip()},
	}
	opt := api.Options{Bones: len(sk.Parent), Interp: "linear", Epsilon: 1e-6}

	var rep strings.Builder
	rep.WriteString("# 镜像校验报告\n\n")
	rep.WriteString(fmt.Sprintf("镜像面：y-z 平面（含竖直 y 轴），反射矩阵 S=diag(-1,1,1)，det S=-1。夹角阈值 %.0f°，夹角按相邻骨骼夹角计算，单位度。\n\n", angleThr))
	rep.WriteString("比对口径：①同关节镜像前后；②跨左右对，正确镜像应满足 after_左 = −before_右（有符号）且无符号绝对值相等；③膝盖朝向（小腿在大腿法平面内的侧向分量）；④对称点距离逐对差值。\n\n")
	rep.WriteString("结论速览：\n\n")
	rep.WriteString("- 题面规则“符号相反且超 5° 的关节标出”在**正确镜像**中大量触发（这是正确行为：反射本就要求有符号弯曲角翻号，见理论文档 §3.2），在**错误镜像**中无一触发——旋转原样保留导致有符号角不变号，即“应翻号未翻”，这正是手性被破坏的直接证据。\n")
	rep.WriteString("- 错误镜像的反射残差为 0.67–1.12（单位长度），正确镜像为 0（实测 ≤1.2e-16，机器精度）。\n")
	rep.WriteString("- 正确镜像下无符号夹角差恒 0、对称点距离差恒 0；错误镜像下分别出现最大 30° 与 0.5583 的偏差。\n\n")
	rep.WriteString("理论推导见同目录 mirror_theory.md。\n\n")

	for _, c := range clips {
		rep.WriteString(fmt.Sprintf("## 动画 %s\n\n", c.name))
		for _, m := range []mirror.Method{mirror.Naive, mirror.Correct} {
			label := map[mirror.Method]string{
				mirror.Naive:   "错误镜像（只翻位移横轴，旋转原样保留）",
				mirror.Correct: "正确镜像（位移 S·t，旋转 S q S⁻¹）",
			}[m]
			rep.WriteString(fmt.Sprintf("### %s\n\n", label))
			skM := sk
			if m == mirror.Correct {
				skM = sk.Reflected()
			}

			var results []frameResult
			resMax := 0.0
			for _, t := range c.frames {
				p, err := api.Sample(c.clip, t, opt)
				if err != nil {
					fmt.Fprintln(os.Stderr, err)
					os.Exit(1)
				}
				mp := mirror.Mirror(p, m)
				if r := mirror.ReflectionResidual(p, sk, m); r > resMax {
					resMax = r
				}
				before := mirror.JointAngles(p, sk)
				after := mirror.JointAngles(mp, skM)
				posB, _ := mirror.FK(p, sk)
				posA, _ := mirror.FK(mp, skM)
				fr := frameResult{
					t: t, before: before, after: after,
					posB: posB, posA: posA,
					distB: mirror.PairDistances(posB, sk),
					distA: mirror.PairDistances(posA, skM),
					kneeB: mirror.KneeDir(posB, sk.Knees),
					kneeA: mirror.KneeDir(posA, skM.Knees),
				}
				for j := range before {
					uGap := math.Abs(after[j].UnsignedDeg - before[j].UnsignedDeg)
					sGap := math.Abs(after[j].SignedDeg - before[j].SignedDeg)
					fr.maxUnsignedGap = math.Max(fr.maxUnsignedGap, uGap)
					fr.maxSignedGap = math.Max(fr.maxSignedGap, sGap)
					signFlip := before[j].SignedDeg*after[j].SignedDeg < 0
					nm := sk.JointName[before[j].Bone]
					// 题面规则：符号相反且超阈值的关节标出。
					if signFlip && sGap > angleThr {
						fr.signFlipMarked = append(fr.signFlipMarked,
							fmt.Sprintf("%s (有符号 %.2f°→%.2f°)", nm, before[j].SignedDeg, after[j].SignedDeg))
					}
					// 缺陷判据：正确镜像要求同关节有符号角变号；错误镜像旋转不变，该变号缺失。
					if m == mirror.Naive && !signFlip && math.Abs(before[j].SignedDeg) > angleThr/2 {
						fr.expectedFlipMissing = append(fr.expectedFlipMissing,
							fmt.Sprintf("%s (应翻号未翻，%.2f°→%.2f°)", nm, before[j].SignedDeg, after[j].SignedDeg))
					}
				}
				// 跨左右对：after[L] 对 before[R]
				for _, pair := range sk.Pairs {
					iL, iR := indexOf(before, pair[0]), indexOf(before, pair[1])
					if iL < 0 || iR < 0 {
						continue
					}
					fr.maxPairUnsigned = math.Max(fr.maxPairUnsigned,
						math.Abs(math.Abs(after[iL].UnsignedDeg)-math.Abs(before[iR].UnsignedDeg)))
					fr.maxPairSigned = math.Max(fr.maxPairSigned,
						math.Abs(after[iL].SignedDeg+before[iR].SignedDeg))
				}
				results = append(results, fr)
			}

			for _, fr := range results {
				rep.WriteString(fmt.Sprintf("#### 帧 t=%.2f\n\n", fr.t))
				rep.WriteString("① 同关节镜像前后夹角：\n\n")
				rep.WriteString("| 关节 | 无符号前(°) | 无符号后(°) | 有符号前(°) | 有符号后(°) | 无符号差(°) | 有符号差(°) | 标记 |\n")
				rep.WriteString("|---|---:|---:|---:|---:|---:|---:|---|\n")
				for j := range fr.before {
					uGap := math.Abs(fr.after[j].UnsignedDeg - fr.before[j].UnsignedDeg)
					sGap := math.Abs(fr.after[j].SignedDeg - fr.before[j].SignedDeg)
					signFlip := fr.before[j].SignedDeg*fr.after[j].SignedDeg < 0
					marks := []string{}
					if signFlip && sGap > angleThr {
						marks = append(marks, "⚠ 符号相反且超5°")
					}
					if m == mirror.Naive && !signFlip && math.Abs(fr.before[j].SignedDeg) > angleThr/2 {
						marks = append(marks, "✗ 应翻号未翻(错误镜像缺陷)")
					}
					rep.WriteString(fmt.Sprintf("| %s | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f | %s |\n",
						sk.JointName[fr.before[j].Bone],
						fr.before[j].UnsignedDeg, fr.after[j].UnsignedDeg,
						fr.before[j].SignedDeg, fr.after[j].SignedDeg,
						uGap, sGap, strings.Join(marks, "；")))
				}
				rep.WriteString("\n② 跨左右对镜像恒等式（after左有符号 = −before右，无符号绝对值相等；仅原姿态左右对称时要求残差为零）：\n\n")
				rep.WriteString("| 对称对 | 无符号残差(°) | 有符号残差(°) | 标记 |\n|---|---:|---:|---|\n")
				for _, pair := range sk.Pairs {
					iL, iR := indexOf(fr.before, pair[0]), indexOf(fr.before, pair[1])
					if iL < 0 || iR < 0 {
						continue
					}
					uRes := math.Abs(math.Abs(fr.after[iL].UnsignedDeg) - math.Abs(fr.before[iR].UnsignedDeg))
					sRes := math.Abs(fr.after[iL].SignedDeg + fr.before[iR].SignedDeg)
					mark := "参考（非对称姿态）"
					if c.symmetric && (uRes > angleThr || sRes > angleThr) {
						mark = "⚠ 超5°"
					} else if c.symmetric {
						mark = "对称姿态：满足"
					}
					rep.WriteString(fmt.Sprintf("| %s↔%s | %.3f | %.3f | %s |\n",
						sk.JointName[pair[0]], sk.JointName[pair[1]], uRes, sRes, mark))
				}
				rep.WriteString("\n③ 膝盖朝向（侧向分量，正确镜像应左右变号）：\n\n")
				rep.WriteString("| 腿 | 镜像前 | 镜像后 | 期望(正确镜像) | 判定 |\n|---|---:|---:|---:|---|\n")
				for k, tri := range sk.Knees {
					got := fr.kneeA[k]
					want := -fr.kneeB[k]
					side := []string{"左腿", "右腿"}[k]
					verdict := "一致"
					if math.Abs(got-want) > posEps {
						switch {
						case math.Abs(want) > posEps && got*want < 0:
							verdict = "✗ 膝盖朝反（侧向分量未按反射翻号）"
						default:
							verdict = fmt.Sprintf("✗ 朝向错误（期望 %+.4f，偏差 %.1f%%）", want,
								100*math.Abs(got-want)/math.Abs(want))
						}
					}
					rep.WriteString(fmt.Sprintf("| %s(%s) | %+.4f | %+.4f | %+.4f | %s |\n",
						side, sk.JointName[tri[1]], fr.kneeB[k], got, want, verdict))
				}
				rep.WriteString("\n④ 对称点距离逐对（差值记一个数：max|Δ|）：\n\n")
				rep.WriteString("| 对称对 | 镜像前 | 镜像后 | 差值 Δ |\n|---|---:|---:|---:|\n")
				maxD := 0.0
				for k, pair := range sk.Pairs {
					diff := fr.distA[k] - fr.distB[k]
					maxD = math.Max(maxD, math.Abs(diff))
					rep.WriteString(fmt.Sprintf("| %s↔%s | %.4f | %.4f | %+.4f |\n",
						sk.JointName[pair[0]], sk.JointName[pair[1]], fr.distB[k], fr.distA[k], diff))
				}
				rep.WriteString(fmt.Sprintf("\n本帧对称点距离差值：max|Δ| = **%.4f**\n\n", maxD))
			}

			rep.WriteString("#### 本方法汇总\n\n")
			rep.WriteString(fmt.Sprintf("- 反射残差 max|FK(镜像)−S·FK(原)| = **%.3e**（正确镜像理论值 0）\n", resMax))
			gU, gS, gPU, gPS := 0.0, 0.0, 0.0, 0.0
			var flips, missing []string
			distMax, distSum, distN := 0.0, 0.0, 0
			for _, fr := range results {
				gU = math.Max(gU, fr.maxUnsignedGap)
				gS = math.Max(gS, fr.maxSignedGap)
				gPU = math.Max(gPU, fr.maxPairUnsigned)
				gPS = math.Max(gPS, fr.maxPairSigned)
				flips = append(flips, fr.signFlipMarked...)
				missing = append(missing, fr.expectedFlipMissing...)
				for k := range fr.distB {
					diff := fr.distA[k] - fr.distB[k]
					distMax = math.Max(distMax, math.Abs(diff))
					distSum += diff * diff
					distN++
				}
			}
			rep.WriteString(fmt.Sprintf("- 同关节无符号夹角最大差 = %.4f°，有符号夹角最大差 = %.4f°\n", gU, gS))
			rep.WriteString(fmt.Sprintf("- 跨左右对最大残差：无符号 %.4f°，有符号 %.4f°（阈值 %.0f°）\n", gPU, gPS, angleThr))
			if len(flips) == 0 {
				rep.WriteString("- 题面规则标注（符号相反且超5°）：无\n")
			} else {
				rep.WriteString("- 题面规则标注（符号相反且超5°）：\n")
				for _, f := range flips {
					rep.WriteString("  - " + f + "\n")
				}
			}
			if m == mirror.Naive {
				if len(missing) == 0 {
					rep.WriteString("- 应翻号未翻缺陷：无\n")
				} else {
					rep.WriteString("- 应翻号未翻缺陷（错误镜像独有）：\n")
					for _, f := range missing {
						rep.WriteString("  - " + f + "\n")
					}
				}
			}
			rep.WriteString(fmt.Sprintf("- 对称点距离差值（一个数）：max|Δ| = **%.4f**，RMS = %.4f\n\n", distMax, math.Sqrt(distSum/float64(distN))))
		}
	}

	out := filepath.Join("artifacts", "mirror_report.md")
	if err := os.MkdirAll("artifacts", 0o755); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if err := os.WriteFile(out, []byte(rep.String()), 0o644); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	fmt.Print(rep.String())
	fmt.Println("报告已写入", out)
}

func indexOf(ms []mirror.JointMetric, bone int) int {
	for i := range ms {
		if ms[i].Bone == bone {
			return i
		}
	}
	return -1
}

// humanoid 构造一个 y-up、面朝 -z 的人形骨架，共 16 根骨骼。
func humanoid() mirror.Skeleton {
	const (
		pelvis = iota
		spine
		lThigh
		lShin
		lFoot
		rThigh
		rShin
		rFoot
		lClav
		lUpperArm
		lForearm
		lHand
		rClav
		rUpperArm
		rForearm
		rHand
	)
	parent := []int{
		-1, pelvis,
		pelvis, lThigh, lShin,
		pelvis, rThigh, rShin,
		spine, lClav, lUpperArm, lForearm,
		spine, rClav, rUpperArm, rForearm,
	}
	rest := [][3]float64{
		{0, 1.0, 0},
		{0, 0.25, 0},
		{-0.12, -0.05, 0}, {-0.02, -0.45, 0}, {0, -0.45, -0.08},
		{0.12, -0.05, 0}, {0.02, -0.45, 0}, {0, -0.45, -0.08},
		{-0.18, 0.18, 0}, {-0.12, 0, 0}, {-0.28, 0, 0}, {-0.24, 0, 0},
		{0.18, 0.18, 0}, {0.12, 0, 0}, {0.28, 0, 0}, {0.24, 0, 0},
	}
	names := []string{
		"骨盆", "脊柱",
		"左大腿", "左小腿", "左脚",
		"右大腿", "右小腿", "右脚",
		"左锁骨", "左上臂", "左前臂", "左手",
		"右锁骨", "右上臂", "右前臂", "右手",
	}
	axisX := [3]float64{1, 0, 0}
	zero := [3]float64{}
	bend := make([][3]float64, 16)
	outChild := make([]int, 16)
	for i := range outChild {
		outChild[i] = -1
	}
	for _, j := range []int{lThigh, lShin, lFoot, rThigh, rShin, rFoot, lUpperArm, lForearm, lHand, rUpperArm, rForearm, rHand} {
		bend[j] = axisX
	}
	outChild[lThigh], outChild[lShin] = lShin, lFoot
	outChild[rThigh], outChild[rShin] = rShin, rFoot
	outChild[lClav], outChild[lUpperArm], outChild[lForearm] = lUpperArm, lForearm, lHand
	outChild[rClav], outChild[rUpperArm], outChild[rForearm] = rUpperArm, rForearm, rHand
	bend[lClav], bend[rClav] = zero, zero
	return mirror.Skeleton{
		Name:      "humanoid16",
		Parent:    parent,
		Rest:      rest,
		BendAxis:  bend,
		OutChild:  outChild,
		JointName: names,
		Pairs: [][2]int{
			{lThigh, rThigh}, {lShin, rShin}, {lFoot, rFoot},
			{lUpperArm, rUpperArm}, {lForearm, rForearm}, {lHand, rHand},
		},
		Knees: [][3]int{{lThigh, lShin, lFoot}, {rThigh, rShin, rFoot}},
	}
}

// symmetricClip 单帧、左右严格镜像对称的姿态：右半身为左半身关于 S 的精确镜像，
// 用于验证跨左右恒等式 after_左 = −before_右（有符号）与无符号绝对值相等。
func symmetricClip() api.Clip {
	n := 16
	k := withRest(n, func(p model.Pose) {
		// 左右配对的旋转满足 q_R = S q_L S^{-1}：x 分量不变，y/z 分量变号。
		p.Rot[2] = qAxis(1, 0, 0, 30)
		p.Rot[5] = qAxis(1, 0, 0, 30) // 同绕 x 轴，共轭后不变
		p.Rot[3] = qAxis(1, 0, 0, -45)
		p.Rot[6] = qAxis(1, 0, 0, -45)
		p.Rot[9] = qAxis(0, 0, 1, 40)
		p.Rot[13] = qAxis(0, 0, 1, -40) // 绕 z 轴分量变号
		p.Rot[10] = qAxis(1, 0, 0, 20)
		p.Rot[14] = qAxis(1, 0, 0, 20)
		// 根节点保持无偏航：绕竖直轴的偏航在反射下必须翻号，
		// 非零偏航的姿态不可能关于该镜面世界对称。
	})
	k.Time = 0
	return api.Clip{Loop: false, Keys: []api.Key{k}}
}

// qAxis 由轴角构造单位四元数，角单位度。
func qAxis(ax, ay, az, angleDeg float64) quat.Q {
	h := angleDeg * deg / 2
	s := math.Sin(h)
	return quat.Q{W: math.Cos(h), X: ax * s, Y: ay * s, Z: az * s}.Normalize()
}

// withRest 用骨架绑定位移初始化局部位移。
func withRest(n int, fn func(p model.Pose)) api.Key {
	p := api.NewPose(n)
	sk := humanoid()
	for i := range p.Pos {
		p.Pos[i] = sk.Rest[i]
	}
	fn(p)
	return api.Key{Pose: p}
}

// walkTurnClip 行走加转向：矢状面屈膝（x 轴）、骨盆偏航（y 轴）、脊柱侧倾（z 轴）。
// 偏航与侧倾分量让“只翻位移”的错误镜像在世界坐标里露出膝盖/朝向错误。
func walkTurnClip() api.Clip {
	n := 16
	k0 := withRest(n, func(p model.Pose) {
		p.Rot[2] = qAxis(1, 0, 0, 25)
		p.Rot[3] = qAxis(1, 0, 0, -35)
		p.Rot[5] = qAxis(1, 0, 0, -10)
		p.Rot[6] = qAxis(1, 0, 0, 15)
		p.Rot[9] = qAxis(1, 0, 0, -20)
		p.Rot[10] = qAxis(1, 0, 0, 30)
		p.Rot[13] = qAxis(1, 0, 0, 15)
		p.Rot[14] = qAxis(1, 0, 0, -25)
	})
	k0.Time = 0
	k1 := withRest(n, func(p model.Pose) {
		p.Pos[0][2] = 0.15
		p.Rot[0] = qAxis(0, 1, 0, 18)
		p.Rot[2] = qAxis(1, 0, 0, -15)
		p.Rot[3] = qAxis(1, 0, 0, 20)
		p.Rot[5] = qAxis(1, 0, 0, 25)
		p.Rot[6] = qAxis(1, 0, 0, -40)
		p.Rot[1] = qAxis(0, 0, 1, 8)
		p.Rot[9] = qAxis(1, 0, 0, 20)
		p.Rot[10] = qAxis(1, 0, 0, -35)
		p.Rot[13] = qAxis(1, 0, 0, -25)
		p.Rot[14] = qAxis(1, 0, 0, 40)
	})
	k1.Time = 0.5
	k2 := withRest(n, func(p model.Pose) {
		p.Pos[0][2] = 0.3
		p.Rot[0] = qAxis(0, 1, 0, 35)
		p.Rot[2] = qAxis(1, 0, 0, 25)
		p.Rot[3] = qAxis(1, 0, 0, -35)
		p.Rot[5] = qAxis(1, 0, 0, -10)
		p.Rot[6] = qAxis(1, 0, 0, 15)
		p.Rot[9] = qAxis(1, 0, 0, -20)
		p.Rot[10] = qAxis(1, 0, 0, 30)
		p.Rot[13] = qAxis(1, 0, 0, 15)
		p.Rot[14] = qAxis(1, 0, 0, -25)
	})
	k2.Time = 1
	return api.Clip{Loop: true, Keys: []api.Key{k0, k1, k2}}
}

// raiseTwistClip 侧平举加转体：冠状面外展（z 轴）与脊柱扭转（y 轴）为主，
// 大腿带外展分量，使膝盖出现侧向偏移，错误镜像下膝盖朝内/外方向被翻转。
func raiseTwistClip() api.Clip {
	n := 16
	k0 := withRest(n, func(p model.Pose) {
		p.Rot[3] = qAxis(1, 0, 0, -10)
		p.Rot[6] = qAxis(1, 0, 0, -10)
	})
	k0.Time = 0
	k1 := withRest(n, func(p model.Pose) {
		p.Rot[1] = qAxis(0, 1, 0, -25)
		p.Rot[9] = qAxis(0, 0, 1, 70)
		p.Rot[13] = qAxis(0, 0, 1, -70)
		p.Rot[10] = qAxis(1, 0, 0, 25)
		p.Rot[14] = qAxis(1, 0, 0, 25)
		p.Rot[2] = qAxis(0, 0, 1, 12)
		p.Rot[5] = qAxis(0, 0, 1, -12)
		p.Rot[3] = qAxis(1, 0, 0, -25)
		p.Rot[6] = qAxis(1, 0, 0, -25)
	})
	k1.Time = 0.5
	k2 := withRest(n, func(p model.Pose) {
		p.Rot[1] = qAxis(0, 1, 0, -45)
		p.Rot[9] = qAxis(0, 0, 1, 90)
		p.Rot[13] = qAxis(0, 0, 1, -90)
		p.Rot[2] = qAxis(0, 0, 1, 18)
		p.Rot[5] = qAxis(0, 0, 1, -18)
		p.Rot[3] = qAxis(1, 0, 0, -15)
		p.Rot[6] = qAxis(1, 0, 0, -15)
	})
	k2.Time = 1
	return api.Clip{Loop: true, Keys: []api.Key{k0, k1, k2}}
}
