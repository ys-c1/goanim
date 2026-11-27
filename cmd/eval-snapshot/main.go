// 快照插值误差评测：输出三组间隔的实测差值、理论界与反解间隔。
package main

import (
	"fmt"
	"math"

	"goanim/internal/eval"
)

func main() {
	const (
		T      = 1.0          // 评测时长（秒）
		δ      = 1.0 / 120.0  // 三帧差分窗口 / 密网格步长（秒）
		tolDeg = 1.0          // 允许姿态夹角差（度）
	)

	curves := eval.DefaultCurves()

	// 二阶导：解析值与三帧中心差分值互相印证。
	mAna := eval.MaxAnalyticD2(curves, T)
	mEst, _ := eval.MaxEstimatedD2(curves, T, δ)
	mQuat := eval.MaxEstimatedD2Quat(curves, T, δ)

	fmt.Println("=== 二阶导最大值 M（弧度/秒²；度/秒²）===")
	fmt.Printf("解析 M              : %.6f  (%.4f °/s²)\n", mAna, mAna*180/math.Pi)
	fmt.Printf("三帧差分 M̂（角度）  : %.6f  (%.4f °/s²)  窗口 δ=%.6fs\n", mEst, mEst*180/math.Pi, δ)
	fmt.Printf("三帧差分 M̂（纯姿态）: %.6f  (%.4f °/s²)\n", mQuat, mQuat*180/math.Pi)
	fmt.Printf("差分/解析 偏差      : %.4f%%\n", 100*(mEst-mAna)/mAna)

	hMaxAna := math.Sqrt(16*(tolDeg*math.Pi/180) / mAna)
	hMaxEst := math.Sqrt(16*(tolDeg*math.Pi/180) / mEst)
	fmt.Println()
	fmt.Println("=== 允许差反推最大快照间隔（容差 ε = 1.0°，h_max = √(16ε/M)）===")
	fmt.Printf("按解析 M  : h_max = %.4f s  (%.2f Hz)\n", hMaxAna, 1/hMaxAna)
	fmt.Printf("按差分 M̂  : h_max = %.4f s  (%.2f Hz)\n", hMaxEst, 1/hMaxEst)

	// 三组间隔：均整除密网格，段中点落在网格上（最坏点可直接量到）。
	hs := []float64{1.0 / 50.0, 1.0 / 25.0, 1.0 / 10.0}
	results := make([]eval.Result, 0, len(hs))
	fmt.Println()
	fmt.Println("=== 三组快照间隔实测（差值按姿态短弧夹角，度）===")
	fmt.Printf("%-8s %-7s %-12s %-12s %-14s %-14s %-10s\n",
		"h(s)", "速率Hz", "实测最大°", "实测均值°", "预测h²M/16(解析)", "预测h²M̂/16(差分)", "判定(ε=1°)")
	for _, h := range hs {
		r := eval.Evaluate(curves, T, δ, h, tolDeg, mAna, mEst)
		results = append(results, r)
		mark := "通过"
		if !r.PassAnalytic {
			mark = "★超差★"
		}
		fmt.Printf("%-8.4f %-7.1f %-12.5f %-12.5f %-14.5f %-14.5f %-10s\n",
			h, r.Rate, r.MaxErrDeg, r.MeanErrDeg, r.PredAnalytic, r.PredEstimated, mark)
	}

	fmt.Println()
	fmt.Println("=== h² 律与 1/16 系数核对 ===")
	base := results[0]
	for i := 1; i < len(results); i++ {
		r := results[i]
		qH := r.H / base.H
		qE := r.MaxErrDeg / base.MaxErrDeg
		fmt.Printf("h 放大 %.2f×：实测误差 %.4f×，h² 预测 %.4f×，比值 %.4f（应趋 1）\n",
			qH, qE, qH*qH, qE/(qH*qH))
	}
	for _, r := range results {
		fmt.Printf("h=%.4fs：实测/解析界 = %.4f（≤1 即界成立），实测占界 %.2f%%；最坏骨=%d @t=%.4fs\n",
			r.H, r.MaxErrDeg/r.PredAnalytic, 100*r.MaxErrDeg/r.PredAnalytic, r.WorstBone+1, r.WorstT)
	}

	fmt.Println()
	fmt.Println("=== 各组由实测差值反解的隐含 h_max* = h·√(ε/e) ===")
	for _, r := range results {
		implied := r.H * math.Sqrt(tolDeg/r.MaxErrDeg)
		mark := ""
		if r.H > implied {
			mark = "（h 超过反解间隔 → 超差）"
		}
		fmt.Printf("h=%.4fs 实测 %.5f° → 反解 h_max*=%.4fs，与理论 h_max=%.4fs 偏差 %+.2f%% %s\n",
			r.H, r.MaxErrDeg, implied, hMaxAna, 100*(implied-hMaxAna)/hMaxAna, mark)
	}
}
