// goanim-drift 量化连续压缩解压造成的姿态漂移，并与 sqrt(n)、n 两条预测曲线比对。
//
// 用法：
//
//	go run ./cmd/goanim-drift                     # 12 bit，四种舍入模式并排
//	go run ./cmd/goanim-drift -bits 10 -nmax 100  # 换量化精度
//	go run ./cmd/goanim-drift -csv drift.csv      # 导出三组逐点数据（长表）
package main

import (
	"encoding/csv"
	"flag"
	"fmt"
	"math"
	"os"
	"strconv"

	"goanim/internal/drift"
)

func main() {
	bits := flag.Int("bits", 12, "每个四元数分量的量化位数")
	nMax := flag.Int("nmax", 100, "最大压缩次数")
	csvPath := flag.String("csv", "", "把各组 1..nmax 的逐点数据写入 CSV")
	flag.Parse()

	rep := drift.BuildReport(*bits, *nMax)
	fmt.Printf("管线: %d bit 分量定点量化，网格 Δ=%.6f°；解压后归一化\n", rep.Bits, rep.StepDeg)
	fmt.Printf("位姿: %d 帧 × %d 骨骼；漂移 = 相对原始段的姿态夹角 θ=2·acos|a·b|\n\n", drift.Frames, drift.Bones)

	printGroup(rep, drift.Dither, "一、Dither：误差独立、零均值",
		"前提成立。各次误差互不相关 → 方差相加 → RMS 按 √n。")
	printGroup(rep, drift.Truncate, "二、Truncate：误差方向相关、且有方向偏置（均值 -Δ/2）",
		"真实连续压缩的典型形态。误差同向叠加 → RMS 按 n。")
	printGroup(rep, drift.Nearest, "三、Nearest：最近点、无抖动（定点数据连续压缩的真实结局）",
		"量化映射幂等，逐位不变≈1；既不 √n 也不 n，而是饱和。")

	if *csvPath != "" {
		if err := writeCSV(*csvPath, rep); err != nil {
			fmt.Fprintln(os.Stderr, "写 CSV 失败:", err)
			os.Exit(1)
		}
		fmt.Fprintf(os.Stderr, "已写出 %s\n", *csvPath)
	}
}

func printGroup(rep drift.Report, m drift.Mode, title, note string) {
	s := rep.SeriesOf(m)
	if s == nil {
		return
	}
	fmt.Println(title)
	fmt.Println("  " + note)
	fmt.Printf("  %-8s %-9s %-8s %-8s %-9s %-9s %-6s %-14s %-8s %-9s %-7s %-9s\n",
		"n", "实测RMS°", "中位°", "最大°", "sqrt预测", "n预测", "更近", "实测/sqrt-1", "ρ", "同号占比", "偏置/Δ", "逐位不变")
	for _, n := range []int{1, 10, 100} {
		p, ok := s.PointAt(n)
		if !ok {
			continue
		}
		smp := s.Samples[n-1]
		fmt.Printf("  %-8d %-9.4f %-8.4f %-8.4f %-9.4f %-9.4f %-6s %-14s %-8s %-9s %-7s %-9.3f\n",
			p.N, p.Measured, p.P50Deg, p.MaxDeg, p.SqrtPred, p.LinPred, p.Closer,
			pct(drift.RelDev(p.Measured, p.SqrtPred)*100),
			rhoStr(p.Rho), agreeStr(smp.SignAgree), biasStr(p.Bias), smp.Unchanged)
	}
	fmt.Printf("  log-log 斜率 [10,100] = %.3f（0.5=√n，1=n，0=饱和）；平均ρ = %+.3f，平均同号占比 = %.3f，平均|偏置|/Δ = %.3f\n\n",
		s.Exponent, s.RhoMean, s.AgreeMean, s.BiasMean)
}

func pct(x float64) string {
	if math.IsNaN(x) {
		return "NaN"
	}
	return fmt.Sprintf("%+.2f%%", x)
}

func rhoStr(x float64) string {
	if math.IsNaN(x) {
		return "NaN"
	}
	return fmt.Sprintf("%+.3f", x)
}

func agreeStr(x float64) string {
	if math.IsNaN(x) {
		return "NaN"
	}
	return fmt.Sprintf("%.3f", x)
}

func biasStr(x float64) string {
	if math.IsNaN(x) {
		return "NaN"
	}
	return fmt.Sprintf("%+.3f", x)
}

func writeCSV(path string, rep drift.Report) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	head := []string{"mode", "n", "rms_deg", "p50_deg", "max_deg", "sqrt_pred_deg", "linear_pred_deg", "rho", "sign_agree", "bias_over_step", "unchanged"}
	if err := w.Write(head); err != nil {
		return err
	}
	for _, s := range rep.Series {
		for _, smp := range s.Samples {
			p, _ := s.PointAt(smp.N)
			row := []string{
				s.Mode.String(), strconv.Itoa(smp.N),
				num(smp.RMSDeg), num(smp.P50Deg), num(smp.MaxDeg),
				num(p.SqrtPred), num(p.LinPred),
				num(smp.Rho), num(smp.SignAgree), num(smp.Bias), num(smp.Unchanged),
			}
			if err := w.Write(row); err != nil {
				return err
			}
		}
	}
	return w.Error()
}

func num(x float64) string {
	if math.IsNaN(x) {
		return "NaN"
	}
	return strconv.FormatFloat(x, 'f', 6, 64)
}
