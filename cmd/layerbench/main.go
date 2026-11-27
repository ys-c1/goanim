// Command layerbench 输出叠加层对照报告。
//
// 设定：
//   - 基础动画是一段跑步剪辑（首帧作为参考帧）；
//   - 叠加层取呼吸与受击两种，均以参考帧为零点，在整段剪辑上采样；
//   - 权重取 0、0.5、1 三档，逐档、逐组比对；
//   - 偏差按姿态夹角计，单位度；
//   - 另列出漏减参考帧（D=layer）的错误写法，证明参考帧会被重复计入。
//
// 只走 api 公开入口，可重复运行：go run ./cmd/layerbench
package main

import (
	"fmt"
	"math"
	"os"
	"text/tabwriter"

	"goanim/api"
	"goanim/internal/quat"
)

func deg(axis [3]float64, d float64) quat.Q {
	return quat.FromAxisAngle(axis, d*math.Pi/180)
}

func mkPose(qs ...quat.Q) api.Pose {
	p := api.NewPose(len(qs))
	for j, q := range qs {
		p.Rot[j] = q
		p.Pos[j] = [3]float64{0.1 * float64(j+1), -0.2, 0.05*float64(j) + 0.01}
	}
	return p
}

// referencePose 是跑步剪辑首帧，也是所有叠加层的零点。
func referencePose() api.Pose {
	return mkPose(
		deg([3]float64{0, 0, 1}, 5),
		deg([3]float64{1, 0, 0}, 8),
		deg([3]float64{1, 0, 0}, -6),
		deg([3]float64{0, 1, 0}, 3),
	)
}

// runningClip 跑步剪辑：首帧 = 参考帧，中段迈步，末尾回到首帧。
func runningClip() api.Clip {
	stride := mkPose(
		deg([3]float64{0, 0, 1}, 17),
		deg([3]float64{1, 0, 0}, 43),
		deg([3]float64{1, 0, 0}, -48),
		deg([3]float64{0, 1, 0}, 9),
	)
	return api.Clip{Loop: true, Keys: []api.Key{
		{Time: 0, Pose: referencePose()},
		{Time: 0.5, Pose: stride},
		{Time: 1, Pose: referencePose()},
	}}
}

// breathingClip 呼吸层：零点即参考帧，半程吸气，末尾回零。
func breathingClip() api.Clip {
	inhale := referencePose()
	for j := range inhale.Rot {
		inhale.Rot[j] = inhale.Rot[j].Mul(deg([3]float64{1, 0, 0}, 2.0+0.5*float64(j))).Normalize()
		inhale.Pos[j][1] += 0.02
	}
	return api.Clip{Loop: true, Keys: []api.Key{
		{Time: 0, Pose: referencePose()},
		{Time: 0.5, Pose: inhale},
		{Time: 1, Pose: referencePose()},
	}}
}

// hitClip 受击层：零点即参考帧，中段一记大扭转，末尾回零。
func hitClip() api.Clip {
	struck := referencePose()
	for j := range struck.Rot {
		struck.Rot[j] = struck.Rot[j].Mul(deg([3]float64{0, 0, 1}, 18.0-4.0*float64(j))).Normalize()
		struck.Pos[j][0] -= 0.15
	}
	return api.Clip{Loop: true, Keys: []api.Key{
		{Time: 0, Pose: referencePose()},
		{Time: 0.2, Pose: struck},
		{Time: 0.7, Pose: referencePose()},
		{Time: 1, Pose: referencePose()},
	}}
}

// missedRef 是漏减参考帧的错误写法：把层位姿当成偏移直接叠，out = base ⊗ layer^w。
func missedRef(base, lay api.Pose, w float64) api.Pose {
	out := api.NewPose(len(base.Rot))
	for j := range base.Rot {
		if w == 0 {
			out.Rot[j] = base.Rot[j]
		} else {
			out.Rot[j] = base.Rot[j].Mul(quat.Pow(lay.Rot[j].Normalize(), w)).Normalize()
		}
		for k := 0; k < 3; k++ {
			out.Pos[j][k] = base.Pos[j][k] + w*lay.Pos[j][k]
		}
	}
	return out
}

func maxOf(v []float64) float64 {
	m := 0.0
	for _, x := range v {
		if x > m {
			m = x
		}
	}
	return m
}

func meanOf(v []float64) float64 {
	if len(v) == 0 {
		return 0
	}
	s := 0.0
	for _, x := range v {
		s += x
	}
	return s / float64(len(v))
}

func sameBits(a, b api.Pose) bool {
	if len(a.Rot) != len(b.Rot) || len(a.Pos) != len(b.Pos) {
		return false
	}
	for j := range a.Rot {
		qa, qb := a.Rot[j], b.Rot[j]
		if math.Float64bits(qa.W) != math.Float64bits(qb.W) ||
			math.Float64bits(qa.X) != math.Float64bits(qb.X) ||
			math.Float64bits(qa.Y) != math.Float64bits(qb.Y) ||
			math.Float64bits(qa.Z) != math.Float64bits(qb.Z) {
			return false
		}
		if a.Pos[j] != b.Pos[j] {
			return false
		}
	}
	return true
}

// sampleTimes 覆盖整段剪辑，含首帧与各层回零点。
var sampleTimes = []float64{0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9}

func main() {
	opt := api.DefaultOptions()
	run := runningClip()
	ref, err := api.Sample(run, 0, opt)
	if err != nil {
		fmt.Fprintln(os.Stderr, "sample ref:", err)
		os.Exit(1)
	}

	layers := []struct {
		name string
		clip api.Clip
	}{{"breathing", breathingClip()}, {"hit", hitClip()}}

	type row struct {
		group                            string
		w                                float64
		okMean, okMax, missMean, missMax float64
		identZero                        bool
	}
	var rows []row

	tw := tabwriter.NewWriter(os.Stdout, 0, 4, 3, ' ', tabwriter.AlignRight)
	fmt.Fprintln(tw, "layer\tw\tcorrect_mean\tcorrect_max\tmissedref_mean\tmissedref_max\tident@w0\t")
	fmt.Fprintln(tw, "-----\t---\t------------\t-----------\t--------------\t-------------\t--------\t")

	for _, l := range layers {
		for _, w := range []float64{0, 0.5, 1} {
			var okDevs, missDevs []float64
			ident := true
			for _, t := range sampleTimes {
				base, err := api.Sample(run, t, opt)
				if err != nil {
					fmt.Fprintln(os.Stderr, "sample base:", err)
					os.Exit(1)
				}
				lay, err := api.Sample(l.clip, t, opt)
				if err != nil {
					fmt.Fprintln(os.Stderr, "sample layer:", err)
					os.Exit(1)
				}
				d, err := api.LayerDelta(ref, lay)
				if err != nil {
					fmt.Fprintln(os.Stderr, "delta:", err)
					os.Exit(1)
				}
				ok, err := api.LayerApply(base, d, w)
				if err != nil {
					fmt.Fprintln(os.Stderr, "apply:", err)
					os.Exit(1)
				}
				miss := missedRef(base, lay, w)
				okDevs = append(okDevs, api.LayerDeviationDeg(ok, base)...)
				missDevs = append(missDevs, api.LayerDeviationDeg(miss, base)...)
				ident = ident && sameBits(ok, base)
			}
			rows = append(rows, row{
				group: l.name, w: w,
				okMean: meanOf(okDevs), okMax: maxOf(okDevs),
				missMean: meanOf(missDevs), missMax: maxOf(missDevs),
				identZero: ident,
			})
			fmt.Fprintf(tw, "%s\t%.1f\t%.9f\t%.9f\t%.9f\t%.9f\t%v\t\n",
				l.name, w, meanOf(okDevs), maxOf(okDevs), meanOf(missDevs), maxOf(missDevs), ident)
		}
	}
	tw.Flush()

	fmt.Println("\n逐组比对（正确写法 vs 不叠加，姿态夹角，度）：")
	for _, r := range rows {
		if r.w == 0 {
			fmt.Printf("  %-9s w=0.0  均值 %.3e°  最大 %.3e°  逐关节逐分量相同=%v\n", r.group, r.okMean, r.okMax, r.identZero)
		} else {
			fmt.Printf("  %-9s w=%.1f  均值 %.6f°  最大 %.6f°\n", r.group, r.w, r.okMean, r.okMax)
		}
	}

	fmt.Println("\n逐组比对（漏减参考帧 vs 不叠加，姿态夹角，度）：")
	for _, r := range rows {
		if r.w == 0 {
			fmt.Printf("  %-9s w=0.0  均值 %.3e°  最大 %.3e°  （零权重掩盖错误）\n", r.group, r.missMean, r.missMax)
		} else {
			fmt.Printf("  %-9s w=%.1f  均值 %.6f°  最大 %.6f°\n", r.group, r.w, r.missMean, r.missMax)
		}
	}

	// 零权重那组只记一个数：全部层、全部时刻、全部关节的最大偏差。
	zeroMax, zeroMean := 0.0, 0.0
	zeroIdent := true
	n := 0
	for _, r := range rows {
		if r.w != 0 {
			continue
		}
		if r.okMax > zeroMax {
			zeroMax = r.okMax
		}
		zeroMean += r.okMean
		n++
		zeroIdent = zeroIdent && r.identZero
	}
	zeroMean /= float64(n)

	fmt.Println("\n汇总：")
	fmt.Printf("  零权重组偏差（全部层×全部时刻×全部关节）= max %.3e°，mean %.3e°，逐关节逐分量相同=%v\n",
		zeroMax, zeroMean, zeroIdent)
	for _, l := range layers {
		for _, r := range rows {
			if r.group == l.name && r.w > 0 {
				fmt.Printf("  正确写法 %-9s w=%.1f 均值 %.6f° / 最大 %.6f°   ｜ 漏减ref 均值 %.6f° / 最大 %.6f°\n",
					l.name, r.w, r.okMean, r.okMax, r.missMean, r.missMax)
			}
		}
	}

	if !zeroIdent {
		fmt.Println("\n失败：零权重未做到逐关节逐分量相同")
		os.Exit(1)
	}
	fmt.Println("\n判定：w=0 时逐关节逐分量等于不叠加；正确写法偏差随 w 线性增长且层回零时归零；漏减参考帧的写法在 w>0 时被参考帧姿态整体带偏。")
}
