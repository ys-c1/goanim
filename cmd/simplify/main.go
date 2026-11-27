// 命令 simplify 演示关键帧变差压缩：生成带不均匀转角的合成 clip，
// 对两组允许误差比较贪心控制点数（2-近似）与合并后实际拟合，
// 并对照变差记账下界。
package main

import (
	"flag"
	"fmt"
	"math"
	"os"

	"goanim/api"
	"goanim/internal/model"
	"goanim/internal/quat"
	"goanim/internal/simplify"
)

func main() {
	fs := flag.NewFlagSet("simplify", flag.ContinueOnError)
	bones := fs.Int("bones", 4, "骨骼数")
	frames := fs.Int("frames", 60, "关键帧数")
	if err := fs.Parse(os.Args[1:]); err != nil {
		os.Exit(2)
	}

	keys := buildClip(*bones, *frames)
	tv := simplify.TotalVariation(keys)
	fmt.Printf("clip: bones=%d frames=%d TV=%.6f rad (%.4f deg)\n", *bones, len(keys), tv, tv*180/math.Pi)
	maxStep, minStep := 0.0, math.Inf(1)
	for i := 1; i < len(keys); i++ {
		s := simplify.PoseAngle(keys[i-1].Pose, keys[i].Pose)
		if s > maxStep {
			maxStep = s
		}
		if s < minStep {
			minStep = s
		}
	}
	fmt.Printf("相邻帧步长: min=%.6f max=%.6f rad（转角不均匀系数 %.2fx）\n\n",
		minStep, maxStep, maxStep/minStep)

	hdr := "eps(rad) eps(deg) segLB ctlLB greedySeg greedyCtl gRatio  mergedSeg mergedCtl mRatio  maxErr    overflow  判定(gRatio)\n"
	fmt.Print(hdr)
	rows := []float64{0.02, 0.04, 0.06, 0.1, 0.2, 0.4, 0.6, 0.9}
	for _, eps := range rows {
		f := simplify.Analyze(keys, eps)
		gRatio := float64(f.GreedySegs) / float64(f.SegLB)
		verdict := "≤2"
		if gRatio > 2.0 {
			verdict = ">2: 取整+少量超长边"
		}
		fmt.Printf("%-8.4f %-8.3f %-5d %-5d %-9d %-9d %-8.3f %-9d %-9d %-7.3f %-10.6f %-9d %s\n",
			eps, eps*180/math.Pi, f.SegLB, f.CtlLB,
			f.GreedySegs, f.GreedySegs+1, gRatio,
			len(f.Anchors)-1, f.Controls(), f.SegRatio,
			f.MaxErr, f.OverflowEdges, verdict)
	}

	for _, eps := range []float64{0.05, 0.15} {
		f := simplify.Analyze(keys, eps)
		fmt.Printf("\n=== eps=%.3f rad 详细块切分（合并后）===\n", eps)
		fmt.Printf("控制点下标 %v\n", f.Anchors)
		for i, b := range f.Blocks {
			tag := ""
			if b.Overflow {
				tag = " [块内含超长边]"
			}
			fmt.Printf("  块%2d 帧[%3d,%3d] 变差=%8.5f 占预算=%6.1f%%%s\n",
				i, b.Start, b.End, b.Variation, 100*b.Variation/eps, tag)
		}
	}
}

// buildClip 生成各骨骼转速不同、且含一处局部急转的关键帧序列，
// 使相邻姿态夹角（转角）明显不均匀。所有帧间步长都远小于 pi，
// 急转区步长约为平缓区的 3~4 倍但仍保持短弧连续。
func buildClip(bones, frames int) []api.Key {
	keys := make([]api.Key, frames)
	type bone struct {
		axis [3]float64
		rate float64
	}
	bc := make([]bone, bones)
	for j := range bc {
		ax := [3]float64{0, 0, 0}
		ax[j%3] = 1
		bc[j] = bone{axis: ax, rate: 0.35 + 0.12*float64(j)}
	}
	dt := 0.05
	for i := 0; i < frames; i++ {
		t := float64(i) * dt
		p := model.NewPose(bones)
		for j := 0; j < bones; j++ {
			// 正弦时移把均匀时间轴扭成不均匀转角。
			ang := bc[j].rate * (t + 0.3*math.Sin(0.8*t))
			// 中段叠加一处平滑但更急的弯：用高斯包络，单步仍小、只是更密。
			kick := 0.5 * math.Exp(-math.Pow((t-1.6)/0.12, 2))
			ang += bc[j].rate * kick
			a := bc[j].axis
			p.Rot[j] = quat.AxisAngle(a[0], a[1], a[2], ang)
		}
		keys[i] = api.Key{Time: t, Pose: p}
	}
	return keys
}
