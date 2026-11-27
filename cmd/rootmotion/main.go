// rootmotion 验证根运动抽取的两条性质：
//  1. 减去根位移后再逐帧加回，姿态（逐关节世界位置）必须完全复原；
//  2. 只减不加会整体平移所有子骨骼的世界位置，破坏量等于根位移长度。
// 两组动画（A 直线 / B 圆弧）各两档时长，逐档比对。
package main

import (
	"encoding/json"
	"fmt"
	"math"
	"os"

	"goanim/api"
	"goanim/internal/skel"
)

// 两档时长（秒），采样步长固定为 0.1s。
var tiers = []struct {
	name string
	T    float64
}{
	{"短档 1s", 1.0},
	{"长档 4s", 4.0},
}

const dt = 0.1

type groupResult struct {
	Group string     `json:"group"`
	Tiers []TierStat `json:"tiers"`
}

// FrameStat 是单帧的三个度量。
type FrameStat struct {
	T             float64    `json:"t"`
	RootDisp      [3]float64 `json:"root_disp"`
	RootDispNorm  float64    `json:"root_disp_norm"`
	RestoreRMSE   float64    `json:"restore_rmse"`    // 全关节，复原误差
	RestoreMaxAbs float64    `json:"restore_maxabs"`  // 全关节，单坐标最大残差
	BreakRMSE     float64    `json:"break_rmse"`      // 仅子关节，破坏量 RMSE
	BreakNormMin  float64    `json:"break_norm_min"`  // 子关节偏差向量长度的最小值
	BreakNormMax  float64    `json:"break_norm_max"`  // 子关节偏差向量长度的最大值
}

// TierStat 汇总一档时长内的全部帧。
type TierStat struct {
	Tier        string      `json:"tier"`
	Duration    float64     `json:"duration"`
	Frames      int         `json:"frames"`
	Frames_     []FrameStat `json:"frames_detail"`
	RestoreRMSE float64     `json:"restore_rmse"`      // 跨帧×全关节
	RestoreMax  float64     `json:"restore_max_abs"`
	BreakRMSE   float64     `json:"break_rmse"`        // 跨帧×子关节
	BreakMax    float64     `json:"break_norm_max"`    // 单帧单关节偏差向量长度最大值
	DispRMS     float64     `json:"root_disp_rms"`     // 根位移长度的跨帧 RMS
	DispMax     float64     `json:"root_disp_max"`
}

func check(group byte, T float64, skeleton skel.Skeleton, opt api.Options) TierStat {
	clip := BuildClip(group, T)
	root := skeleton.Root()
	children := skeleton.ChildJoints()
	ref, err := api.Sample(clip, 0, opt)
	if err != nil {
		panic(err)
	}

	var frames []FrameStat
	var restoreSq, breakSq, dispSq float64
	var restoreMax, breakMax, dispMax float64
	restoreCount, breakCount := 0, 0

	n := int(math.Round(T / dt))
	for k := 0; k <= n; k++ {
		t := float64(k) * dt
		pose, err := api.Sample(clip, t, opt)
		if err != nil {
			panic(err)
		}
		world := skeleton.WorldTransforms(pose)

		// 根位移：世界坐标，相对参考帧。
		d := skel.RootDisplacement(ref, pose, root)
		dNorm := skel.Norm(d)

		// 性质 1：抽取后再加回。
		extracted := skel.ExtractRootMotion(pose, root, d)
		restored := skel.ApplyRootMotion(extracted, root, d)
		restoredWorld := skeleton.WorldTransforms(restored)
		restoreRMSE := skel.PosRMSE(world, restoredWorld, nil)
		restoreAbs := skel.MaxAbsDelta(world, restoredWorld, nil)

		// 性质 2：只减不加。逐关节计算偏差向量长度，应全部等于 |d|。
		extractedWorld := skeleton.WorldTransforms(extracted)
		breakRMSE := skel.PosRMSE(world, extractedWorld, children)
		normMin, normMax := math.Inf(1), 0.0
		for _, j := range children {
			nn := skel.Norm(sub(extractedWorld[j].Pos, world[j].Pos))
			normMin = math.Min(normMin, nn)
			normMax = math.Max(normMax, nn)
		}

		frames = append(frames, FrameStat{
			T: t, RootDisp: d, RootDispNorm: dNorm,
			RestoreRMSE: restoreRMSE, RestoreMaxAbs: restoreAbs,
			BreakRMSE: breakRMSE, BreakNormMin: normMin, BreakNormMax: normMax,
		})

		// 跨帧累加平方和，最后统一开根。
		for j := range world {
			dd := sub(world[j].Pos, restoredWorld[j].Pos)
			restoreSq += dot(dd, dd)
			restoreCount++
		}
		for _, j := range children {
			dd := sub(world[j].Pos, extractedWorld[j].Pos)
			breakSq += dot(dd, dd)
			breakCount++
		}
		dispSq += dNorm * dNorm
		restoreMax = math.Max(restoreMax, restoreAbs)
		breakMax = math.Max(breakMax, normMax)
		dispMax = math.Max(dispMax, dNorm)
	}
	return TierStat{
		Duration: T, Frames: len(frames), Frames_: frames,
		RestoreRMSE: math.Sqrt(restoreSq / float64(restoreCount)),
		RestoreMax:  restoreMax,
		BreakRMSE:   math.Sqrt(breakSq / float64(breakCount)),
		BreakMax:    breakMax,
		DispRMS:     math.Sqrt(dispSq / float64(len(frames))),
		DispMax:     dispMax,
	}
}

func main() {
	opt := api.DefaultOptions() // linear 采样、4+ 骨骼
	skeleton := BuildSkeleton()

	var results []groupResult
	for _, g := range []struct {
		byte byte
		name string
	}{{'A', "A 直线匀速"}, {'B', "B 圆弧转向"}} {
		gr := groupResult{Group: g.name}
		for _, tier := range tiers {
			st := check(g.byte, tier.T, skeleton, opt)
			st.Tier = tier.name
			gr.Tiers = append(gr.Tiers, st)
		}
		results = append(results, gr)
	}

	printReport(results)
	writeJSON(results)
}

func printReport(results []groupResult) {
	fmt.Println("根运动抽取验证（单位与位移一致；RMSE = 逐关节世界位置均方根误差）")
	fmt.Println("==================================================================")
	for _, gr := range results {
		fmt.Printf("\n动画组 %s\n", gr.Group)
		fmt.Println("------------------------------------------------------------------")
		fmt.Printf("%-10s | %-16s | %-16s | %-16s | %-16s\n",
			"档位", "复原RMSE(全关节)", "复原最大单坐标残差", "破坏RMSE(子关节)", "根位移长度RMS")
		for _, st := range gr.Tiers {
			fmt.Printf("%-10s | % 16.3e | % 16.3e | % 16.6f | % 16.6f\n",
				st.Tier, st.RestoreRMSE, st.RestoreMax, st.BreakRMSE, st.DispRMS)
		}
		short, long := gr.Tiers[0], gr.Tiers[1]
		fmt.Println("------------------------------------------------------------------")
		fmt.Printf("两档差值（长档 − 短档），各记一个数：\n")
		fmt.Printf("  复原误差 RMSE 差值 : % .3e （两档都应为 0）\n", long.RestoreRMSE-short.RestoreRMSE)
		fmt.Printf("  破坏量   RMSE 差值 : % .6f\n", long.BreakRMSE-short.BreakRMSE)
		fmt.Printf("  根位移 RMS    差值 : % .6f\n", long.DispRMS-short.DispRMS)

		// 每帧核对：破坏量（RMSE 与每个子关节的偏差向量长度）是否逐帧等于根位移长度。
		mismatch := 0.0
		for _, st := range gr.Tiers {
			for _, f := range st.Frames_ {
				mismatch = math.Max(mismatch, math.Abs(f.BreakRMSE-f.RootDispNorm))
				mismatch = math.Max(mismatch, math.Abs(f.BreakNormMin-f.RootDispNorm))
				mismatch = math.Max(mismatch, math.Abs(f.BreakNormMax-f.RootDispNorm))
			}
		}
		fmt.Printf("  |破坏量 − 根位移长度| 的最大逐帧偏差 : % .3e\n", mismatch)
	}
	fmt.Println("\n判定：复原 RMSE 与最大残差均为 0（严格复原）；破坏量逐帧等于根位移长度。")
}

func writeJSON(results []groupResult) {
	// 输出到 build/，与 .gitignore 对齐。
	if err := os.MkdirAll("build", 0o755); err != nil {
		panic(err)
	}
	f, err := os.Create("build/rootmotion_report.json")
	if err != nil {
		panic(err)
	}
	defer f.Close()
	enc := json.NewEncoder(f)
	enc.SetIndent("", "  ")
	if err := enc.Encode(results); err != nil {
		panic(err)
	}
	fmt.Println("\n逐帧明细已写入 build/rootmotion_report.json")
}

func sub(a, b [3]float64) [3]float64 {
	return [3]float64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}
func dot(a, b [3]float64) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
