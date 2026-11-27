// Package main 是循环播放验收程序：对剪辑做 10 遍循环采样，
// 逐条核对首末夹角、角速度上限、相邻帧突跳与循环点速度连续性。
// 不修改被测内核，只通过 api.Sample 采样。
package main

import (
	"encoding/json"
	"fmt"
	"math"
	"os"
	"sort"

	"goanim/api"
	"goanim/internal/quat"
)

// 验收门限（结论中必须逐条出现的具体数值）。
const (
	fps          = 30.0 // 采样帧率
	loops        = 10   // 循环播放遍数
	perLoop      = 30   // 每遍帧数
	bones        = 4
	gateAngleDeg = 0.5  // 门限1：首末帧姿态夹角 < 0.5°（取最差骨骼）
	gateRatio    = 2.0  // 门限3：相邻帧姿态差 ≤ 内部中位数 × 2.0
	gateVelMul   = 1.5  // 门限2：角速度上限 = 1.5 × 剪辑内部中位角速度
	gateCont     = 0.10 // 附加门限4：循环点两侧速度相对偏差 ≤ 10%
)

// zQ 构造绕 z 轴旋转 deg 度的单位四元数。
func zQ(deg float64) quat.Q {
	r := deg * math.Pi / 180.0
	return quat.Q{W: math.Cos(r / 2), Z: math.Sin(r / 2)}
}

// clipA 复现 cmd/goanim 演示剪辑：两关键帧，全部骨骼同一四元数，
// 末段姿态与首帧差异很大（天然坏循环点）。
func clipA() api.Clip {
	q := quat.Q{W: 1, X: 0.2, Y: 0.1, Z: 0.05}.Normalize()
	a := api.NewPose(bones)
	b := api.NewPose(bones)
	for j := range b.Rot {
		b.Rot[j] = q
	}
	return api.Clip{Loop: true, Keys: []api.Key{
		{Time: 0, Pose: a},
		{Time: 1, Pose: b},
	}}
}

// clipB 构造一段近闭环剪辑：每帧一个关键帧（时刻 0..29/30），
// 绕 z 轴三角波运动，内部每帧步进恒为 δ=0.36°（各骨骼按比例缩放），
// 仅末帧（m=29）残留 0.9° 闭环缺陷。循环回绕帧为首帧本身。
func clipB() api.Clip {
	const delta = 0.36
	scales := []float64{1.0, 0.75, 1.1, 0.5}
	keys := make([]api.Key, perLoop)
	for m := 0; m < perLoop; m++ {
		var alpha float64
		switch {
		case m <= 14:
			alpha = float64(m) * delta
		case m <= 28:
			alpha = float64(perLoop-m) * delta // m=28 时为 2δ
		default:
			alpha = 0.9 // 末帧残留缺陷（完美循环此处应为 0）
		}
		p := api.NewPose(bones)
		for j := range p.Rot {
			p.Rot[j] = zQ(alpha * scales[j])
		}
		keys[m] = api.Key{Time: float64(m) / fps, Pose: p}
	}
	return api.Clip{Loop: true, Keys: keys}
}

// endFrameTime 是循环采样器实际输出的末帧时刻（局部 m=29）。
// t=last 的关键帧会被循环回绕折回 t=0，永远不会作为末帧被采样。
func endFrameTime() float64 { return float64(perLoop-1) / fps }

// applyEndFrame 把修正姿态写到末帧：末关键帧时刻即末帧时刻的剪辑直接替换；
// 稀疏剪辑（如演示剪辑 A，末关键帧在 t=1 不可达）把末关键帧移到末帧时刻再改写，
// 避免零宽度时间区间。修正量只作用在末帧，其它关键帧不动。
func applyEndFrame(c api.Clip, pose api.Pose) api.Clip {
	out := cloneClip(c)
	te := endFrameTime()
	last := len(out.Keys) - 1
	if out.Keys[last].Time == te {
		out.Keys[last].Pose = pose
		return out
	}
	out.Keys[last].Time = te
	out.Keys[last].Pose = pose
	sort.SliceStable(out.Keys, func(i, j int) bool { return out.Keys[i].Time < out.Keys[j].Time })
	return out
}

// midpointCorrect 把末帧旋转修正为倒数第二帧与首帧的 slerp 中点，
// 使循环点两侧步长严格相等（速度连续）。
func midpointCorrect(c api.Clip) api.Clip {
	opt := api.DefaultOptions()
	prev, _ := api.Sample(c, float64(perLoop-2)/fps, opt)
	p := api.NewPose(bones)
	for j := range p.Rot {
		p.Rot[j] = quat.Slerp(prev.Rot[j], c.Keys[0].Pose.Rot[j], 0.5)
		p.Pos[j] = c.Keys[0].Pose.Pos[j]
	}
	return applyEndFrame(c, p)
}

// exactClose 另一种末帧修正：直接把末帧姿态吸到首帧（精确闭环），
// 用于展示只满足首末夹角、但循环点速度不连续的对照。
func exactClose(c api.Clip) api.Clip {
	p := api.NewPose(bones)
	for j := range p.Rot {
		p.Rot[j] = c.Keys[0].Pose.Rot[j]
		p.Pos[j] = c.Keys[0].Pose.Pos[j]
	}
	return applyEndFrame(c, p)
}

func cloneClip(c api.Clip) api.Clip {
	keys := make([]api.Key, len(c.Keys))
	for i, k := range c.Keys {
		np := api.NewPose(len(k.Pose.Rot))
		for j := range np.Rot {
			np.Rot[j] = k.Pose.Rot[j]
			np.Pos[j] = k.Pose.Pos[j]
		}
		keys[i] = api.Key{Time: k.Time, Pose: np}
	}
	return api.Clip{Loop: c.Loop, Keys: keys}
}

// StepResult 是一条相邻帧边（含循环点回绕边）的实测值。
type StepResult struct {
	From int       `json:"from"`
	To   int       `json:"to"`
	Seam bool      `json:"seam"`
	Deg  []float64 `json:"angleDeg"` // 每根骨骼的姿态夹角（度）
}

// VariantResult 是一个剪辑变体的完整验收结果。
type VariantResult struct {
	Name          string             `json:"name"`
	DefectD       float64            `json:"penultimateToFirstDeg"` // D*：采样器输出的倒数第二帧到首帧最大夹角
	CorrectionDeg []float64          `json:"correctionOnLastFrame"` // 末帧修正量：原末帧到修正末帧的每骨骼夹角（度）
	SeamAngles    []float64          `json:"seamAnglesDeg"`         // 10 遍各自的首末帧夹角（取最差骨骼）
	Exceeded      int                `json:"exceededLoops"`         // 门限1 超限遍数
	VelMax        float64            `json:"velMaxDegPerSec"`       // 门限2 实测最大角速度
	VelLimit      float64            `json:"velLimitDegPerSec"`     // 门限2 上限
	RatioMax      float64            `json:"ratioMax"`              // 门限3 实测最大倍数
	ContMax       float64            `json:"continuityMax"`         // 门限4 循环点速度相对偏差最大值
	Steps         []StepResult       `json:"steps,omitempty"`
	Pass          map[string]bool    `json:"pass"`
	Margin        map[string]float64 `json:"margin"` // 实测值减门限，负数为余量
}

func median(xs []float64) float64 {
	cp := append([]float64(nil), xs...)
	sort.Float64s(cp)
	n := len(cp)
	if n%2 == 1 {
		return cp[n/2]
	}
	return (cp[n/2-1] + cp[n/2]) / 2
}

func evaluate(name string, c, base api.Clip, rawFloat bool) VariantResult {
	opt := api.Options{Bones: bones, Interp: "linear", Epsilon: 1e-6}

	// localTime 把局部帧 m 映射到单周期内的采样时刻。
	// 末帧 m=29 的名义时刻等于 last，会被内核先回绕成 0（clip.go:22-33 的
	// 回绕先于端点钳制缺陷），故回退一个远小于帧间隔的安全量，使其严格
	// 落在最后一个插值区间内、采到末关键帧姿态。
	localTime := func(m int) float64 {
		t := float64(m) / fps
		if m == perLoop-1 {
			t -= 1e-9
		}
		return t
	}
	// sampleOne 在单个周期内采样局部帧 m，不走内核循环回绕，
	// 从而绕开 clip.go 的回绕缺陷，量到剪辑与末帧修正本身的循环质量。
	sampleOne := func(m int) []quat.Q {
		p, err := api.Sample(c, localTime(m), opt)
		if err != nil {
			fmt.Fprintln(os.Stderr, "sample failed:", err)
			os.Exit(1)
		}
		return append([]quat.Q(nil), p.Rot...)
	}
	sampleBase := func(m int) []quat.Q {
		p, err := api.Sample(base, localTime(m), opt)
		if err != nil {
			fmt.Fprintln(os.Stderr, "sample failed:", err)
			os.Exit(1)
		}
		return append([]quat.Q(nil), p.Rot...)
	}

	// rawFloat 模式：原样走内核循环回绕（带缺陷），作为缺陷实测证据。
	sampleRaw := func(k int) []quat.Q {
		p, err := api.Sample(c, float64(k)/fps, opt)
		if err != nil {
			fmt.Fprintln(os.Stderr, "sample failed:", err)
			os.Exit(1)
		}
		return append([]quat.Q(nil), p.Rot...)
	}

	// 10 遍 × 30 帧 + 末遍回绕所需 2 帧，共 302 帧；手动按周期拼接，
	// 帧 k 的局部帧号为 k mod 30，周期边界天然形成回绕边。
	total := loops*perLoop + 2
	frames := make([][]quat.Q, total)
	if rawFloat {
		for k := 0; k < total; k++ {
			frames[k] = sampleRaw(k)
		}
	} else {
		for k := 0; k < total; k++ {
			frames[k] = sampleOne(k % perLoop)
		}
	}

	// 末帧修正量：同一末帧局部时刻下，原剪辑与修正后剪辑的姿态夹角。
	baseLast := sampleBase(perLoop - 1)
	corrLast := sampleOne(perLoop - 1)
	correction := make([]float64, bones)
	for j := 0; j < bones; j++ {
		correction[j] = quat.Angle(baseLast[j], corrLast[j]) * 180 / math.Pi
	}

	seamSet := map[int]bool{}
	for s := 0; s < loops; s++ {
		// 边 k->k+1，k 为每遍末帧（局部 m=29），k+1 回绕到下一遍首帧。
		seamSet[(s+1)*perLoop-1] = true
	}

	// 内部参考：所有非循环点边的每骨骼中位步长。
	ref := make([]float64, bones)
	for j := 0; j < bones; j++ {
		interior := []float64{}
		for k := 0; k+1 < loops*perLoop; k++ {
			if seamSet[k] {
				continue
			}
			interior = append(interior, quat.Angle(frames[k][j], frames[k+1][j])*180/math.Pi)
		}
		ref[j] = median(interior)
	}
	refWorst := ref[0]
	for _, r := range ref {
		if r > refWorst {
			refWorst = r
		}
	}
	velLimit := gateVelMul * refWorst * fps

	res := VariantResult{
		Name:          name,
		CorrectionDeg: correction,
		SeamAngles:    []float64{},
		Steps:         []StepResult{},
		Pass:          map[string]bool{},
		Margin:        map[string]float64{},
	}

	// D*：采样器实际输出的倒数第二帧（首遍 m=28）到首帧的最差骨骼夹角。
	for j := 0; j < bones; j++ {
		d := quat.Angle(frames[perLoop-2][j], frames[0][j]) * 180 / math.Pi
		if d > res.DefectD {
			res.DefectD = d
		}
	}

	velMax, ratioMax := 0.0, 0.0
	for k := 0; k+1 <= loops*perLoop; k++ { // 含第 10 遍回绕边，共 300 条
		st := StepResult{From: k, To: k + 1, Seam: seamSet[k], Deg: make([]float64, bones)}
		for j := 0; j < bones; j++ {
			d := quat.Angle(frames[k][j], frames[k+1][j]) * 180 / math.Pi
			st.Deg[j] = d
			if v := d * fps; v > velMax {
				velMax = v
			}
			if r := d / ref[j]; r > ratioMax {
				ratioMax = r
			}
		}
		res.Steps = append(res.Steps, st)
		if st.Seam {
			worst := 0.0
			for _, d := range st.Deg {
				if d > worst {
					worst = d
				}
			}
			res.SeamAngles = append(res.SeamAngles, worst)
		}
	}
	res.VelMax = velMax
	res.VelLimit = velLimit
	res.RatioMax = ratioMax

	for _, a := range res.SeamAngles {
		if a >= gateAngleDeg {
			res.Exceeded++
		}
	}

	// 门限4：循环点两侧速度连续性。比较回绕边（末帧->下一遍首帧）
	// 与它前一条边（m=28->末帧），相对内部中位步长取偏差，10 遍取最大。
	for s := 0; s < loops; s++ {
		lastIdx := (s + 1) * perLoop // 末帧 k=(s+1)·30-1 的下一个索引
		for j := 0; j < bones; j++ {
			inDeg := quat.Angle(frames[lastIdx-1][j], frames[lastIdx][j]) * 180 / math.Pi
			outDeg := quat.Angle(frames[lastIdx][j], frames[lastIdx+1][j]) * 180 / math.Pi
			dev := math.Abs(outDeg-inDeg) / ref[j]
			if dev > res.ContMax {
				res.ContMax = dev
			}
		}
	}

	res.Pass["g1_angle"] = res.Exceeded == 0
	res.Pass["g2_velocity"] = velMax <= velLimit
	res.Pass["g3_no_jump"] = ratioMax <= gateRatio
	res.Pass["g4_continuity"] = res.ContMax <= gateCont

	res.Margin["g1_angle_deg"] = maxSlice(res.SeamAngles) - gateAngleDeg
	res.Margin["g2_velocity_deg_per_s"] = velMax - velLimit
	res.Margin["g3_ratio"] = ratioMax - gateRatio
	res.Margin["g4_continuity"] = res.ContMax - gateCont
	return res
}

func maxSlice(xs []float64) float64 {
	m := xs[0]
	for _, x := range xs[1:] {
		if x > m {
			m = x
		}
	}
	return m
}

func main() {
	a := clipA()
	b := clipB()
	variants := []VariantResult{
		evaluate("A_raw_demo_clip", a, a, false),
		evaluate("A_raw_float_timing_bug_probe", a, a, true),
		evaluate("A_midpoint_corrected", midpointCorrect(a), a, false),
		evaluate("A_exact_close_last_frame", exactClose(a), a, false),
		evaluate("B_raw_near_loop", b, b, false),
		evaluate("B_raw_float_timing_bug_probe", b, b, true),
		evaluate("B_midpoint_corrected", midpointCorrect(b), b, false),
		evaluate("B_exact_close_last_frame", exactClose(b), b, false),
	}

	out := map[string]any{
		"config": map[string]any{
			"fps": fps, "loops": loops, "framesPerLoop": perLoop, "bones": bones,
			"gate1_angle_deg":                       gateAngleDeg,
			"gate2_velocity_mul_of_interior_median": gateVelMul,
			"gate3_ratio":                           gateRatio,
			"gate4_continuity":                      gateCont,
			"timing":                                "rational loop index + in-loop time; rawFloat variant probes kernel float wraparound",
		},
		"variants": variants,
	}
	data, err := json.MarshalIndent(out, "", "  ")
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if err := os.WriteFile("artifacts/loopcheck.json", data, 0o644); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}

	fmt.Printf("%-28s %8s %10s %7s %10s %10s %9s %9s %s\n",
		"variant", "D* deg", "corr deg", "exceed", "velMax", "velLimit", "ratioMax", "contMax", "pass(1/2/3/4)")
	for _, v := range variants {
		corrMax := 0.0
		for _, x := range v.CorrectionDeg {
			if x > corrMax {
				corrMax = x
			}
		}
		fmt.Printf("%-28s %8.4f %10.4f %4d/10 %10.3f %10.3f %9.3f %9.3f  %v/%v/%v/%v\n",
			v.Name, v.DefectD, corrMax, v.Exceeded, v.VelMax, v.VelLimit, v.RatioMax, v.ContMax,
			v.Pass["g1_angle"], v.Pass["g2_velocity"], v.Pass["g3_no_jump"], v.Pass["g4_continuity"])
	}
}
