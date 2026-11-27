// 命令 ikflip 沿目标轨迹逐帧运行两骨 IK，定位肘部翻转帧，
// 并与解析求出的分支临界点（两解重合时刻）逐点对账。
package main

import (
	"flag"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"sort"
	"strings"

	"goanim/internal/ik"
	"goanim/internal/traj"
	"goanim/internal/twobone"
	"goanim/internal/vec3"
)

const (
	// 翻转判据：帧间肘部方向跳变同时超过 15° 和“邻域基线（中位数）”的 4 倍，
	// 既滤除正常连续运动，又能在不同帧率下稳定识别临界点附近的孤立跳变。
	flipFloorDeg = 15.0
	flipMedianX  = 4.0
	denseSteps   = 200001
)

type flipEvent struct {
	Frame   int
	T       float64
	JumpDeg float64 // 相邻帧肘部方向夹角
	BranchA int
	BranchB int
}

type report struct {
	tr             traj.Trajectory
	chain          twobone.Chain
	fps            int
	frames         []twobone.Frame
	jumps          []float64 // 长度与 frames 相同，首帧为 NaN
	threshold      float64
	criticals      []traj.Critical
	flips          []flipEvent
	nIntervals     int  // 连续时间钳制区间总数
	nInner, nOuter int  // 内（d<dmin）/ 外（d>dmax）钳制区间数
	identityOK     bool // 临界点数 == 2×钳制区间数
}

func main() {
	fps := flag.Int("fps", 60, "逐帧采样帧率")
	outDir := flag.String("out", "artifacts/ikflip", "报告与 CSV 输出目录")
	flag.Parse()

	if err := os.MkdirAll(*outDir, 0o755); err != nil {
		fatal(err)
	}

	chain := twobone.Chain{
		Root: vec3.V{},
		R1:   traj.R1,
		R2:   traj.R2,
		Pole: vec3.V{Z: 1}, // 固定 pole 方向，垂直于轨迹所在 XY 平面
		Ref:  vec3.V{Y: 1}, // 肘部朝向的固定参考方向（世界系 +Y）
	}
	trajs := []traj.Trajectory{traj.CenterEllipse(), traj.ShiftedEllipse()}

	var reps []report
	for _, tr := range trajs {
		reps = append(reps, buildReport(chain, tr, *fps))
	}

	path := filepath.Join(*outDir, fmt.Sprintf("report_fps%d.md", *fps))
	f, err := os.Create(path)
	if err != nil {
		fatal(err)
	}
	defer f.Close()
	for _, rep := range reps {
		writeMarkdown(f, rep)
		writeCSV(rep, *outDir)
	}
	for _, rep := range reps {
		printConsole(rep)
	}
	fmt.Printf("报告已写入 %s\n", path)
}

func buildReport(chain twobone.Chain, tr traj.Trajectory, fps int) report {
	n := int(math.Round(tr.Period * float64(fps)))
	frames := make([]twobone.Frame, n)
	var prev *vec3.V
	for k := 0; k < n; k++ {
		t := float64(k) / float64(fps)
		fr := chain.Solve(t, tr.At(t), prev)
		frames[k] = fr
		elbow := fr.Elbow
		prev = &elbow
	}

	jumps := make([]float64, n)
	jumps[0] = math.NaN()
	for k := 1; k < n; k++ {
		jumps[k] = vec3.AngleDeg(frames[k-1].ElbowDir, frames[k].ElbowDir)
	}
	threshold := flipFloorDeg
	if med := median(jumps[1:]); med*flipMedianX > threshold {
		threshold = med * flipMedianX
	}

	var flips []flipEvent
	for k := 1; k < n; k++ {
		if jumps[k] > threshold {
			flips = append(flips, flipEvent{
				Frame: k, T: frames[k].T, JumpDeg: jumps[k],
				BranchA: frames[k-1].Branch, BranchB: frames[k].Branch,
			})
		}
	}

	cs := append(
		traj.FindCriticals(tr, chain.DMax(), traj.KindFullyExtended, 4096),
		traj.FindCriticals(tr, chain.DMin(), traj.KindFoldedBack, 4096)...,
	)
	traj.SortCriticals(cs)

	ni, nInner, nOuter := denseIntervals(chain, tr)

	return report{
		tr: tr, chain: chain, fps: fps, frames: frames, jumps: jumps,
		threshold: threshold, criticals: cs, flips: flips,
		nIntervals: ni, nInner: nInner, nOuter: nOuter,
		identityOK: len(cs) == 2*ni,
	}
}

// denseIntervals 在密集连续时间网格上统计钳制区间（d<dmin 或 d>dmax 的
// 连通段）个数。每个钳制区间内肘部方向走一段连续路径，区间端点正是
// 重合临界点；这是不依赖离散帧率的连续时间结构量，用于交叉校验
// “临界点个数 = 2×钳制区间数”，并定位翻转所在的钳制段。
func denseIntervals(chain twobone.Chain, tr traj.Trajectory) (intervals int, inner, outer int) {
	var prev *vec3.V
	prevClamped := false
	firstClamped, firstInner := false, false
	for i := 0; i <= denseSteps; i++ {
		t := float64(i) / denseSteps * tr.Period
		fr := chain.Solve(t, tr.At(t), prev)
		elbow := fr.Elbow
		prev = &elbow
		isInner := fr.Dist < chain.DMin()
		if i == 0 {
			firstClamped, firstInner = fr.Clamped, isInner
		}
		if fr.Clamped && !prevClamped {
			intervals++
			if isInner {
				inner++
			} else {
				outer++
			}
		}
		prevClamped = fr.Clamped
	}
	// 周期环上首尾同属一个钳制段时合并（t=0 与 t=period 是同一时刻）。
	if firstClamped && prevClamped {
		intervals--
		if firstInner {
			inner--
		} else {
			outer--
		}
	}
	return intervals, inner, outer
}

func median(xs []float64) float64 {
	cp := append([]float64(nil), xs...)
	sort.Float64s(cp)
	if len(cp) == 0 {
		return 0
	}
	return cp[len(cp)/2]
}

type criticalRow struct {
	tc             float64
	kind           traj.Kind
	nearest        int
	bracket        [2]int
	jumpLo, jumpHi float64 // 包围两帧各自的帧间跳变
	verdict        string
}

type flipRow struct {
	frame     int
	t         float64
	jumpDeg   float64
	nearTc    float64 // 最近临界点时间
	nearFrame int
	distFrame int
	verdict   string
}

func criticalRows(rep report) []criticalRow {
	n := len(rep.frames)
	var rows []criticalRow
	for _, c := range rep.criticals {
		exact := c.T * float64(rep.fps)
		lo := int(math.Floor(exact))
		hi := lo + 1
		nearest := int(math.Round(exact))
		if nearest >= n {
			nearest = n - 1
		}
		if hi >= n {
			hi = n - 1
		}
		jLo, jHi := math.NaN(), math.NaN()
		if lo > 0 {
			jLo = rep.jumps[lo]
		}
		if hi > 0 {
			jHi = rep.jumps[hi]
		}
		maxJ := math.Max(nonNaN(jLo), nonNaN(jHi))
		v := "边界处连续（无翻转）"
		if maxJ > rep.threshold {
			v = "边界帧即翻转 ✓"
		}
		rows = append(rows, criticalRow{
			tc: c.T, kind: c.Kind, nearest: nearest, bracket: [2]int{lo, hi},
			jumpLo: jLo, jumpHi: jHi, verdict: v,
		})
	}
	return rows
}

func flipRows(rep report) []flipRow {
	var rows []flipRow
	for _, fl := range rep.flips {
		row := flipRow{frame: fl.Frame, t: fl.T, jumpDeg: fl.JumpDeg, distFrame: math.MaxInt}
		for _, c := range rep.criticals {
			nearest := int(math.Round(c.T * float64(rep.fps)))
			if d := abs(fl.Frame - nearest); d < row.distFrame {
				row.distFrame = d
				row.nearTc = c.T
				row.nearFrame = nearest
			}
		}
		switch {
		case row.distFrame == 0:
			row.verdict = "与临界帧精确对上 ✓"
		case row.distFrame == 1:
			row.verdict = "差 1 帧 ⚠"
		default:
			row.verdict = fmt.Sprintf("偏离临界点 %d 帧（翻转在钳制区最近点，非边界）", row.distFrame)
		}
		rows = append(rows, row)
	}
	return rows
}

func nonNaN(x float64) float64 {
	if math.IsNaN(x) {
		return 0
	}
	return x
}

func abs(x int) int {
	if x < 0 {
		return -x
	}
	return x
}

func writeMarkdown(f *os.File, rep report) {
	fmt.Fprintf(f, "## %s（fps=%d，R1=%.1f R2=%.1f，dmin=%.1f dmax=%.1f）\n\n",
		rep.tr.Name, rep.fps, rep.chain.R1, rep.chain.R2, rep.chain.DMin(), rep.chain.DMax())
	fmt.Fprintf(f, "- 解析临界点（重合条件 d=dmax 或 d=dmin 的全部时刻）：**%d 个**\n", len(rep.criticals))
	identity := "成立 ✓"
	if !rep.identityOK {
		identity = "不成立 ✗（求根或区间计数有误）"
	}
	fmt.Fprintf(f, "- 恒等式校验：临界点数 %d == 2×钳制区间数 %d —— %s\n",
		len(rep.criticals), 2*rep.nIntervals, identity)
	fmt.Fprintf(f, "- 逐帧实测翻转帧（跳变 > max(%.0f°, %.0f×中位数)=%.2f°）：**%d 帧**\n\n",
		flipFloorDeg, flipMedianX, rep.threshold, len(rep.flips))

	fmt.Fprintln(f, "### 表 A：解析临界点（两解重合时刻）与所在帧的实际跳变")
	fmt.Fprintln(f, "| 临界时刻 t | 重合类型 | 最近帧 | 包围帧 | 包围帧跳变(°) | 边界处结论 |")
	fmt.Fprintln(f, "|-----------|----------|--------|--------|--------------|-----------|")
	for _, r := range criticalRows(rep) {
		fmt.Fprintf(f, "| %.6f | %s | %d | %d,%d | %.2f / %.2f | %s |\n",
			r.tc, r.kind, r.nearest, r.bracket[0], r.bracket[1],
			nonNaN(r.jumpLo), nonNaN(r.jumpHi), r.verdict)
	}
	fmt.Fprintln(f)

	fmt.Fprintln(f, "### 表 B：逐帧实测翻转帧 → 最近临界点对账（差一帧标出）")
	fmt.Fprintln(f, "| 翻转帧 | t | 帧间跳变(°) | 最近临界时刻 | 临界帧 | 帧距 | 结论 |")
	fmt.Fprintln(f, "|-------|---|------------|-------------|--------|------|------|")
	if len(flipRows(rep)) == 0 {
		fmt.Fprintln(f, "| - | - | - | - | - | - | 本轨迹无实测翻转 |")
	}
	for _, r := range flipRows(rep) {
		fmt.Fprintf(f, "| %d | %.4f | %.2f | %.6f | %d | %d | %s |\n",
			r.frame, r.t, r.jumpDeg, r.nearTc, r.nearFrame, r.distFrame, r.verdict)
	}
	fmt.Fprintln(f)

	fmt.Fprintln(f, "### 逐帧结果（肘部方向与参考方向 +Y 的夹角，单位度）")
	fmt.Fprintln(f, "| 帧 | t | 目标(x,y) | d | 可达 | 钳制 | 分支 | 奇异 | 夹角 θ(°) | 帧间跳变(°) | 翻转 |")
	fmt.Fprintln(f, "|----|---|-----------|---|------|------|------|------|-----------|------------|------|")
	flipSet := map[int]bool{}
	for _, fl := range rep.flips {
		flipSet[fl.Frame] = true
	}
	for k, fr := range rep.frames {
		jump := "-"
		if k > 0 {
			jump = fmt.Sprintf("%.2f", rep.jumps[k])
		}
		flip := ""
		if flipSet[k] {
			flip = "◀ 翻转"
		}
		branch := fmt.Sprintf("%+d", fr.Branch)
		if fr.Branch == 0 {
			branch = "0(重合)"
		}
		fmt.Fprintf(f, "| %d | %.4f | (%.3f, %.3f) | %.4f | %v | %v | %s | %v | %.3f | %s | %s |\n",
			k, fr.T, fr.Target.X, fr.Target.Y, fr.Dist, fr.Reachable, fr.Clamped, branch, fr.Singular,
			fr.ThetaDeg, jump, flip)
	}
	fmt.Fprintln(f)
}

func writeCSV(rep report, outDir string) {
	name := "t1_axial"
	if strings.HasPrefix(rep.tr.Name, "T2") {
		name = "t2_nearroot"
	}
	path := filepath.Join(outDir, fmt.Sprintf("%s_fps%d.csv", name, rep.fps))
	f, err := os.Create(path)
	if err != nil {
		fatal(err)
	}
	defer f.Close()
	fmt.Fprintln(f, "frame,t,target_x,target_y,d,d_eff,reachable,clamped,singular,branch,theta_deg,delta_deg,flip")
	flipSet := map[int]bool{}
	for _, fl := range rep.flips {
		flipSet[fl.Frame] = true
	}
	for k, fr := range rep.frames {
		jump := ""
		if k > 0 {
			jump = fmt.Sprintf("%.6f", rep.jumps[k])
		}
		flip := 0
		if flipSet[k] {
			flip = 1
		}
		fmt.Fprintf(f, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%v,%v,%v,%d,%.6f,%s,%d\n",
			k, fr.T, fr.Target.X, fr.Target.Y, fr.Dist, fr.DistEff, fr.Reachable, fr.Clamped, fr.Singular,
			fr.Branch, fr.ThetaDeg, jump, flip)
	}
}

func printConsole(rep report) {
	fmt.Printf("==== %s  fps=%d ====\n", rep.tr.Name, rep.fps)
	identity := "OK"
	if !rep.identityOK {
		identity = "MISMATCH"
	}
	fmt.Printf("临界点 %d 个（=2×钳制区间 %d，%s）| 内区间 %d 外区间 %d | 阈值 %.2f° | 实测翻转 %d 帧\n",
		len(rep.criticals), rep.nIntervals, identity, rep.nInner, rep.nOuter, rep.threshold, len(rep.flips))
	fmt.Println("  表A 临界点:")
	for _, r := range criticalRows(rep) {
		fmt.Printf("    t=%.6f [%s] 最近帧=%d 包围=[%d,%d] 跳变=%.2f/%.2f° -> %s\n",
			r.tc, r.kind, r.nearest, r.bracket[0], r.bracket[1],
			nonNaN(r.jumpLo), nonNaN(r.jumpHi), r.verdict)
	}
	fmt.Println("  表B 翻转帧对账:")
	for _, r := range flipRows(rep) {
		fmt.Printf("    翻转帧=%d t=%.4f 跳变=%.2f° 最近临界点 t=%.6f(帧%d) 帧距=%d -> %s\n",
			r.frame, r.t, r.jumpDeg, r.nearTc, r.nearFrame, r.distFrame, r.verdict)
	}
	// 与仓库既有标量 IK 的一致性抽查：肘部内角应等于 ik.TwoBone。
	for k := 0; k < len(rep.frames); k += 9 {
		fr := rep.frames[k]
		want, err := ik.TwoBone(rep.chain.R1, rep.chain.R2, fr.DistEff)
		if err != nil {
			continue
		}
		dir, _ := vec3.Normalize(vec3.Sub(fr.Target, rep.chain.Root))
		wristPoint := vec3.Add(rep.chain.Root, vec3.Scale(dir, fr.DistEff))
		toShoulder := vec3.Sub(rep.chain.Root, fr.Elbow)
		toWrist := vec3.Sub(wristPoint, fr.Elbow)
		got := math.Acos(clamp(vec3.Dot(toShoulder, toWrist)/(vec3.Norm(toShoulder)*vec3.Norm(toWrist)), -1, 1))
		if math.Abs(got-want) > 1e-9 {
			fmt.Printf("  警告: 帧 %d 肘部内角与 ik.TwoBone 不一致 %.3e\n", k, got-want)
		}
	}
	fmt.Println()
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

func fatal(err error) {
	fmt.Fprintln(os.Stderr, err)
	os.Exit(1)
}
