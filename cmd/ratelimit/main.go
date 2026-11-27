// ratelimit 命令合成三组带少数爆发帧的动作，在两档角速度上限、
// 两档段数下对比分段速率分配与单一时速率，并把明细写入 artifacts/ratelimit。
package main

import (
	"encoding/csv"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strconv"

	"goanim/internal/model"
	"goanim/internal/ratelimit"
)

const (
	frames = 60
	fps    = 30.0
	dt     = 1.0 / fps
	bones  = 4
)

// burst 是包络上的一个高斯尖峰：中心帧 center、宽度 width、幅度 amp（度/秒）。
type burst struct {
	center, width, amp float64
}

type clipSpec struct {
	name   string
	base   float64
	bursts []burst
}

// syntheticClip 是合成动作及其逐帧角速度（度/秒），按骨骼分列。
type syntheticClip struct {
	name        string
	keys        []model.Key
	perBone     [bones][]float64
	speeds      []float64 // 跨骨骼最大值，即 ratelimit 实际使用的序列
}

// 各骨骼固定转轴互不相同，幅度按 scale 缩放，0 号骨骼承担完整包络。
var axes = [bones][3]float64{
	{1, 0, 0},
	{0, 1, 0},
	{0, 0, 1},
	{1, 1, 0},
}

var scales = [bones]float64{1.0, 0.8, 0.65, 0.5}

func buildClip(spec clipSpec) *syntheticClip {
	envelope := make([]float64, frames-1)
	for i := range envelope {
		v := spec.base + 8*math.Sin(float64(i)*0.9)
		for _, b := range spec.bursts {
			d := float64(i) - b.center
			v += b.amp * math.Exp(-(d*d)/(2*b.width*b.width))
		}
		envelope[i] = v
	}

	c := &syntheticClip{name: spec.name, speeds: make([]float64, frames-1)}
	for j := 0; j < bones; j++ {
		c.perBone[j] = make([]float64, frames-1)
	}

	// 每根骨骼绕固定轴累积旋转，逐帧增量角 = 包络 * 缩放 / fps。
	cumAngle := [bones]float64{}
	c.keys = make([]model.Key, frames)
	for f := 0; f < frames; f++ {
		pose := model.NewPose(bones)
		for j := 0; j < bones; j++ {
			pose.Rot[j] = ratelimit.AxisAngle(axes[j], cumAngle[j])
		}
		c.keys[f] = model.Key{Time: float64(f) * dt, Pose: pose}
		if f+1 < frames {
			peak := 0.0
			for j := 0; j < bones; j++ {
				w := envelope[f] * scales[j]
				c.perBone[j][f] = w
				if w > peak {
					peak = w
				}
				cumAngle[j] += w * math.Pi / 180.0 * dt
			}
			c.speeds[f] = peak
		}
	}
	return c
}

func main() {
	specs := []clipSpec{
		// 挥臂：单一窄爆发，峰值约 440 度/秒。
		{name: "arm_swing", base: 110, bursts: []burst{{center: 29, width: 1.4, amp: 330}}},
		// 转身：一宽一窄两个爆发，峰值约 350 度/秒。
		{name: "turn", base: 90, bursts: []burst{
			{center: 19, width: 1.8, amp: 260},
			{center: 44, width: 1.2, amp: 130},
		}},
		// 跳跃落地：两处爆发，落地处最猛，峰值约 380 度/秒。
		{name: "jump_land", base: 70, bursts: []burst{
			{center: 14, width: 1.6, amp: 180},
			{center: 42, width: 1.5, amp: 310},
		}},
	}
	clips := make([]*syntheticClip, len(specs))
	for i, s := range specs {
		clips[i] = buildClip(s)
	}

	limits := []float64{180, 360}
	segCounts := []int{3, 5}
	outDir := filepath.Join("artifacts", "ratelimit")
	if err := os.MkdirAll(outDir, 0o755); err != nil {
		fail(err)
	}

	writeSpeedCSVs(clips, outDir)

	summaryFile, err := os.Create(filepath.Join(outDir, "summary.csv"))
	if err != nil {
		fail(err)
	}
	defer summaryFile.Close()
	summary := csv.NewWriter(summaryFile)
	_ = summary.Write([]string{"clip", "limit_deg_per_s", "segments", "uniform_rate",
		"uniform_duration_s", "segment_duration_s", "reduction_pct", "capped_duration_s", "reduction_capped_pct"})

	segFile, err := os.Create(filepath.Join(outDir, "segments.csv"))
	if err != nil {
		fail(err)
	}
	defer segFile.Close()
	segCSV := csv.NewWriter(segFile)
	_ = segCSV.Write([]string{"clip", "limit_deg_per_s", "segments", "segment", "start_frame",
		"end_frame", "peak_deg_per_s", "over_frames", "peak_excess_deg_per_s", "rate", "rate_capped"})

	for _, L := range limits {
		for _, s := range segCounts {
			fmt.Printf("\n===== 上限 %.0f 度/秒，段数 %d =====\n", L, s)
			fmt.Printf("%-10s %8s %12s %12s %10s\n", "动作", "单一时速率", "单一时长(s)", "分段时长(s)", "缩短比例")
			for _, c := range clips {
				plan, err := ratelimit.Allocate(c.speeds, dt, L, s)
				if err != nil {
					fail(err)
				}
				reduced := plan.Reduction() * 100
				fmt.Printf("%-10s %8.4f %12.3f %12.3f %9.2f%%\n",
					c.name, plan.UniformRate, plan.DurationUniform, plan.DurationSegment, reduced)
				_ = summary.Write([]string{
					c.name,
					strconv.FormatFloat(L, 'f', 0, 64),
					strconv.Itoa(s),
					strconv.FormatFloat(plan.UniformRate, 'f', 4, 64),
					strconv.FormatFloat(plan.DurationUniform, 'f', 4, 64),
					strconv.FormatFloat(plan.DurationSegment, 'f', 4, 64),
					strconv.FormatFloat(reduced, 'f', 2, 64),
					strconv.FormatFloat(plan.DurationCapped, 'f', 4, 64),
					strconv.FormatFloat(plan.ReductionCapped()*100, 'f', 2, 64),
				})
				for _, seg := range plan.Segments {
					_ = segCSV.Write([]string{
						c.name,
						strconv.FormatFloat(L, 'f', 0, 64),
						strconv.Itoa(s),
						strconv.Itoa(seg.Index),
						strconv.Itoa(seg.StartFrame),
						strconv.Itoa(seg.EndFrame),
						strconv.FormatFloat(seg.PeakDeg, 'f', 2, 64),
						strconv.Itoa(seg.OverFrames),
						strconv.FormatFloat(seg.PeakExcess, 'f', 2, 64),
						strconv.FormatFloat(plan.Rates[seg.Index], 'f', 4, 64),
						strconv.FormatFloat(plan.RatesCapped[seg.Index], 'f', 4, 64),
					})
				}
			}
		}
	}
	summary.Flush()
	segCSV.Flush()
	if err := summary.Error(); err != nil {
		fail(err)
	}
	if err := segCSV.Error(); err != nil {
		fail(err)
	}

	// 分段明细（含每段超限帧数与峰值差值）完整打印一次：上限 180、段数 5。
	fmt.Println("\n===== 分段明细（上限 180 度/秒，段数 5）=====")
	for _, c := range clips {
		plan, err := ratelimit.Allocate(c.speeds, dt, 180, 5)
		if err != nil {
			fail(err)
		}
		fmt.Printf("\n[%s]\n", c.name)
		fmt.Printf("%4s %8s %12s %8s %14s %10s %10s\n",
			"段", "帧区间", "峰值(度/秒)", "超限帧", "峰值差值(度/秒)", "速率", "限1速率")
		for _, seg := range plan.Segments {
			fmt.Printf("%4d %4d-%-3d %12.2f %8d %14.2f %10.4f %10.4f\n",
				seg.Index, seg.StartFrame, seg.EndFrame-1, seg.PeakDeg,
				seg.OverFrames, seg.PeakExcess, plan.Rates[seg.Index], plan.RatesCapped[seg.Index])
		}
	}
	fmt.Println("\nCSV 已写入", outDir)
}

func writeSpeedCSVs(clips []*syntheticClip, outDir string) {
	for _, c := range clips {
		f, err := os.Create(filepath.Join(outDir, "speeds_"+c.name+".csv"))
		if err != nil {
			fail(err)
		}
		w := csv.NewWriter(f)
		_ = w.Write([]string{"frame_interval", "time_s", "bone0", "bone1", "bone2", "bone3", "max_deg_per_s"})
		for i, v := range c.speeds {
			row := []string{
				strconv.Itoa(i),
				strconv.FormatFloat(float64(i)*dt, 'f', 4, 64),
			}
			for j := 0; j < bones; j++ {
				row = append(row, strconv.FormatFloat(c.perBone[j][i], 'f', 2, 64))
			}
			row = append(row, strconv.FormatFloat(v, 'f', 2, 64))
			_ = w.Write(row)
		}
		w.Flush()
		f.Close()
	}
}

func fail(err error) {
	fmt.Fprintln(os.Stderr, "ratelimit failed:", err)
	os.Exit(1)
}
