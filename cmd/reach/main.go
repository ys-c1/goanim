// Command reach 生成两骨链轨迹可达性报告：
// 对每条轨迹解析求出到肩的距离极值，固定上骨长解出下骨长的可行区间，
// 再用逐点判定核对区间结论并标出不可达点坐标。
package main

import (
	"flag"
	"fmt"
	"math"
	"os"

	"goanim/internal/reach"
)

type group struct {
	name string
	path reach.Path
	a    float64
	bs   []float64 // 要逐点核对的下骨长；空表示用区间的 lo/中值/hi 核对
	n    int
}

func main() {
	out := flag.String("o", "", "输出文件，留空则写 stdout")
	n := flag.Int("n", 64, "逐点判定的均匀采样段数")
	flag.Parse()

	var sb []byte
	emit := func(format string, args ...any) {
		sb = append(sb, []byte(fmt.Sprintf(format, args...))...)
	}

	t3 := reach.Arc{C: reach.Vec2{Y: 4}, R: 4, Theta0: -math.Pi / 2, Theta1: math.Pi / 2}
	groups := []group{
		{"T1 line segment", reach.Segment{
			A: reach.Vec2{X: 2.5, Y: 1.25}, B: reach.Vec2{X: 1.5, Y: 0.75}}, 2, nil, *n},
		{"T2 concentric arc", reach.Arc{
			R: 4, Theta0: -math.Pi / 2, Theta1: math.Pi / 2}, 2, nil, *n},
		{"T3 eccentric arc", t3, 4.5, []float64{4.5}, *n},
		{"T3 eccentric arc (empty interval)", t3, 3, []float64{3}, 16},
	}

	emit("# 两骨链轨迹可达性报告\n\n")
	emit("由 `cmd/reach` 生成，复算：`go run ./cmd/reach`。长度单位为骨骼单位，肩在原点。\n\n")

	emit("## 判定式\n\n")
	emit("上骨长 a、下骨长 b，单点 P 可达当且仅当 `|a-b| <= |P| <= a+b`，即\n\n")
	emit("```\n内半径 rIn(a,b) = |a-b|\n外半径 rOut(a,b) = a+b\n```\n\n")
	emit("令轨迹到肩的距离为 r(u)，`dMin=min r`、`dMax=max r`，则\n\n")
	emit("```\n全程可达 <=> |a-b| <= dMin 且 a+b >= dMax.          (R)\n```\n\n")
	emit("固定 a 解 b：由 `|a-b| <= dMin` 得 `a-dMin <= b <= a+dMin`，\n")
	emit("由 `a+b >= dMax` 得 `b >= dMax-a`，再要求 `b > 0`，故\n\n")
	emit("```\nb ∈ [ max(0, dMax-a, a-dMin), a+dMin ]，\n下界为 0 时区间应理解为 (0, a+dMin].\n```\n\n")
	emit("区间非空 `<=> 2a >= dMax-dMin`。圆环径向宽度为\n")
	emit("`rOut-rIn = 2*min(a,b)`，所以轨迹径向幅度超过 2a 时，任何 b 都补不上；\n")
	emit("这也说明：**固定 a 无解时，不存在任何 b**。\n\n")
	emit("单调性：rOut 对 a、b 都严格递增。rIn 只在 a=b 的每一侧对单个骨长单调\n")
	emit("（a>b 时随 a 增、随 b 减；a<b 时相反），它不是两骨长度的联合单调函数，\n")
	emit("沿 a=b 恒为 0。宽度 rOut-rIn=2*min(a,b) 对 a、b 都单调不减。\n\n")

	emit("## 各轨迹的径向极值与 a 的下界\n\n")
	emit("| 轨迹 | dMin | dMax | 幅度 | a_min=(dMax-dMin)/2 |\n")
	emit("|---|---|---|---|---|\n")
	for _, g := range groups {
		dMin, dMax := g.path.Distances()
		emit("| %s | %.4f | %.4f | %.4f | %.4f |\n", g.name, dMin, dMax, dMax-dMin, (dMax-dMin)/2)
	}
	emit("\n")

	emit("## 长度区间与逐点判定\n\n")
	emit("| 轨迹 | a | dMin | dMax | 区间 [lo,hi] | b | 采样点数 | r 实测范围 | 不可达点数 | 结论 |\n")
	emit("|---|---|---|---|---|---|---|---|---|---|\n")

	for _, g := range groups {
		dMin, dMax := g.path.Distances()
		lo, hi, ok := reach.Interval(g.a, dMin, dMax)
		bs := g.bs
		if len(bs) == 0 && ok {
			bs = []float64{lo, (lo + hi) / 2, hi}
		}
		isStr := "∅（无解）"
		if ok {
			isStr = fmt.Sprintf("[%.4f,%.4f]", lo, hi)
		}
		for _, bb := range bs {
			pts, err := reach.Scan(g.path, g.a, bb, g.n)
			if err != nil {
				fmt.Fprintln(os.Stderr, err)
				os.Exit(1)
			}
			loR, hiR, bad := math.Inf(1), 0.0, 0
			for _, s := range pts {
				loR = math.Min(loR, s.R)
				hiR = math.Max(hiR, s.R)
				if !s.OK {
					bad++
				}
			}
			verdict := "全程可达"
			if bad > 0 {
				verdict = "存在不可达点"
			}
			emit("| %s | %.3f | %.4f | %.4f | %s | %.4f | %d | [%.4f,%.4f] | %d | %s |\n",
				g.name, g.a, dMin, dMax, isStr, bb, len(pts), loR, hiR, bad, verdict)
		}
	}

	emit("\n## 不可达点坐标\n\n")
	for _, g := range groups {
		for _, bb := range g.bs {
			pts, _ := reach.Scan(g.path, g.a, bb, g.n)
			bad := 0
			for _, s := range pts {
				if !s.OK {
					bad++
				}
			}
			if bad == 0 {
				continue
			}
			rIn, rOut, _ := reach.Annulus(g.a, bb)
			emit("### %s，a=%.3f b=%.3f（圆环 [%.4f,%.4f]）\n\n", g.name, g.a, bb, rIn, rOut)
			emit("共 %d/%d 个采样点不可达：\n\n", bad, len(pts))
			emit("| u | x | y | r | 原因 |\n|---|---|---|---|---|\n")
			for _, s := range pts {
				if s.OK {
					continue
				}
				why := "r 超出外半径"
				if s.R < rIn {
					why = "r 小于内半径"
				}
				emit("| %.4f | %.4f | %.4f | %.4f | %s |\n", s.U, s.P.X, s.P.Y, s.R, why)
			}
			emit("\n")
		}
	}

	if *out != "" {
		if err := os.WriteFile(*out, sb, 0o644); err != nil {
			fmt.Fprintln(os.Stderr, err)
			os.Exit(1)
		}
		return
	}
	os.Stdout.Write(sb)
}
