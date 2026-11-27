// Command deviation 复现"实测角偏差三项分解"实验。
//
// 管道：真值曲线 → 关键帧（时刻按帧步长取整到整数帧号）→ 线性插值（内核
// clip.Eval，同轴 slerp 等价于角度线性插值）→ 16 位量化 → 实测角。
// 三项偏差：量化（随位数）、插值（随采样密度）、取整（随步长）。
package main

import (
	"encoding/csv"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strconv"

	"goanim/internal/clip"
	"goanim/internal/model"
	"goanim/internal/quat"
)

const (
	duration = 1.0     // 片段时长 s
	evalDt   = 1.0 / 60 // 表格帧格（评价步长）s，帧号 0..60
	bitsStd  = 16      // 量化位数（任务给定）
	hLoose   = 0.125   // 采样密度·稀疏档：关键帧间隔 s
	hDense   = 0.0625  // 采样密度·加密档：关键帧间隔 s
	budget   = 2.0     // 总偏差上限，度
	nFrame   = 60      // 帧数（不含第 0 帧）
)

type joint struct {
	id   string
	name string
	a, k float64 // θ(t) = a·sin(2π·k·t)，度
}

var joints = []joint{
	{"J0", "肩关节", 30, 1},
	{"J1", "肘关节", 8, 2},
	{"J2", "腕关节", 4, 3},
	{"J3", "指关节", 2.5, 3.5},
}

func theta(j joint, t float64) float64 { return j.a * math.Sin(2*math.Pi*j.k*t) }

func m1(j joint) float64 { return j.a * 2 * math.Pi * j.k } // max|θ'|，度/秒

func m2(j joint) float64 { return j.a * 4 * math.Pi * math.Pi * j.k * j.k } // max|θ''|，度/秒²

func quatOf(deg float64) quat.Q {
	half := deg * math.Pi / 360
	return quat.Q{W: math.Cos(half), Z: math.Sin(half)}
}

func angleOf(q quat.Q) float64 { return 2 * math.Atan2(q.Z, q.W) * 180 / math.Pi }

// quantize 把角度按 bits 位量化到 [-180,180]。
func quantize(deg float64, bits int) float64 {
	levels := math.Exp2(float64(bits)) - 1
	return math.Round((deg+180)/360*levels)/levels*360 - 180
}

// buildKeys 生成关键帧：间隔 h；snap 时把时刻按 dtSnap 取整到整数帧号；
// quant 时把角度按 bits 位量化。
func buildKeys(j joint, h, dtSnap float64, snap bool, bits int, quant bool) []model.Key {
	n := int(math.Round(duration / h))
	keys := make([]model.Key, 0, n+1)
	for k := 0; k <= n; k++ {
		ta := float64(k) * h
		tm := ta
		if snap {
			tm = math.Round(ta/dtSnap) * dtSnap
		}
		a := theta(j, ta)
		if quant {
			a = quantize(a, bits)
		}
		p := model.NewPose(1)
		p.Rot[0] = quatOf(a)
		keys = append(keys, model.Key{Time: tm, Pose: p})
	}
	return keys
}

// sample 走内核 clip.Eval 的 linear 路径采样，取回角度（度）。
func sample(keys []model.Key, t float64) float64 {
	p, err := clip.Eval(keys, false, t, "linear", 1)
	if err != nil {
		panic(err)
	}
	return angleOf(p.Rot[0])
}

func maxOverFrames(f func(t float64) float64) float64 {
	m := 0.0
	for i := 0; i <= nFrame; i++ {
		if d := math.Abs(f(float64(i) * evalDt)); d > m {
			m = d
		}
	}
	return m
}

// quantErr 量化项：同样的取整关键帧，比有无量化。
func quantErr(j joint, h, dtSnap float64, bits int) float64 {
	off := buildKeys(j, h, dtSnap, true, bits, false)
	on := buildKeys(j, h, dtSnap, true, bits, true)
	return maxOverFrames(func(t float64) float64 { return sample(on, t) - sample(off, t) })
}

// interpErr 插值项：精确时刻、精确角度，比真值。
func interpErr(j joint, h float64) float64 {
	exact := buildKeys(j, h, 0, false, 0, false)
	return maxOverFrames(func(t float64) float64 { return sample(exact, t) - theta(j, t) })
}

// roundErr 取整项：比关键帧时刻取整与否（量化状态两边一致，可外加）。
func roundErr(j joint, h, dtSnap float64, bits int, quant bool) float64 {
	exact := buildKeys(j, h, dtSnap, false, bits, quant)
	snap := buildKeys(j, h, dtSnap, true, bits, quant)
	return maxOverFrames(func(t float64) float64 { return sample(snap, t) - sample(exact, t) })
}

func main() {
	fmt.Println("== 实验1 量化项 vs 位数（h=加密档, 步长=1/60, 四关节取最大）==")
	for _, bits := range []int{8, 10, 12, 14, 16} {
		m := 0.0
		for _, j := range joints {
			if e := quantErr(j, hDense, evalDt, bits); e > m {
				m = e
			}
		}
		fmt.Printf("bits=%2d  max|e量化|=%.6f\n", bits, m)
	}

	fmt.Println("\n== 实验2 插值项 vs 采样密度（无取整无量化，逐关节）==")
	fmt.Printf("%-14s", "h\\关节")
	for _, j := range joints {
		fmt.Printf("%12s", j.id)
	}
	fmt.Println()
	for _, h := range []float64{0.25, hLoose, hDense, 0.03125} {
		fmt.Printf("%-14.4f", h)
		for _, j := range joints {
			fmt.Printf("%12.6f", interpErr(j, h))
		}
		fmt.Println()
	}

	fmt.Println("\n== 实验3 取整项 vs 步长（h=加密档, 无量化，逐关节；上界=M1·步长/2）==")
	fmt.Printf("%-12s %12s %12s %12s %12s\n", "步长", "J0", "J1", "J2", "J3")
	for _, dt := range []float64{1.0 / 60, 1.0 / 120, 1.0 / 240} {
		fmt.Printf("%-12.6f", dt)
		for _, j := range joints {
			fmt.Printf(" %12.6f", roundErr(j, hDense, dt, bitsStd, false))
		}
		fmt.Println()
		fmt.Printf("%-12s", "  上界")
		for _, j := range joints {
			fmt.Printf(" %12.6f", m1(j)*dt/2)
		}
		fmt.Println()
	}

	fmt.Println("\n== 实验4 交叉独立性：每项只认自己的杠杆 ==")
	fmt.Println("量化项 vs 采样密度（bits=16, 步长=1/60）:")
	for _, h := range []float64{hLoose, hDense} {
		m := 0.0
		for _, j := range joints {
			if e := quantErr(j, h, evalDt, bitsStd); e > m {
				m = e
			}
		}
		fmt.Printf("  h=%.4f  max|e量化|=%.6f\n", h, m)
	}
	fmt.Println("量化项 vs 步长（bits=16, h=加密档）:")
	for _, dt := range []float64{1.0 / 60, 1.0 / 120} {
		m := 0.0
		for _, j := range joints {
			if e := quantErr(j, hDense, dt, bitsStd); e > m {
				m = e
			}
		}
		fmt.Printf("  步长=%.6f  max|e量化|=%.6f\n", dt, m)
	}
	fmt.Println("插值项 vs 位数（h=加密档, 精确时刻, 逐关节总误差）:")
	for _, bits := range []int{0, 8, 16} {
		fmt.Printf("  bits=%2d ", bits)
		for _, j := range joints {
			exact := buildKeys(j, hDense, 0, false, bits, bits > 0)
			e := maxOverFrames(func(t float64) float64 { return sample(exact, t) - theta(j, t) })
			fmt.Printf(" %12.6f", e)
		}
		fmt.Println()
	}
	fmt.Println("  (bits=0 为不量化；8→16 位量化项降 256 倍，插值项纹丝不动)")
	fmt.Println("取整项 vs 位数（h=加密档, 步长=1/60, 两边同位数量化）:")
	for _, bits := range []int{8, 16} {
		fmt.Printf("  bits=%2d ", bits)
		for _, j := range joints {
			fmt.Printf(" %12.6f", roundErr(j, hDense, evalDt, bits, true))
		}
		fmt.Println()
	}
	fmt.Println("取整项 vs 采样密度（步长=1/60, 无量化）:")
	for _, h := range []float64{hLoose, hDense} {
		fmt.Printf("  h=%.4f ", h)
		for _, j := range joints {
			fmt.Printf(" %12.6f", roundErr(j, h, evalDt, bitsStd, false))
		}
		fmt.Println()
	}

	fmt.Println("\n== 预算反解（总上限 B=2.0°, bits=16, 步长=1/60）==")
	sQ := 180.0 / (math.Exp2(bitsStd) - 1)
	fmt.Printf("s量化 = 180/(2^16-1) = %.6f\n", sQ)
	fmt.Printf("%-4s %10s %10s %10s %10s %10s %10s %10s\n", "关节", "M1", "M2", "s取整", "s插值", "h需求", "实际e插值", "缺口")
	for _, j := range joints {
		sR := m1(j) * evalDt / 2
		sI := budget - sQ - sR
		hReq := math.Sqrt(8 * sI / m2(j))
		eI := interpErr(j, hDense)
		gap := ""
		if eI > sI {
			gap = strconv.FormatFloat(eI-sI, 'f', 6, 64)
		}
		fmt.Printf("%-4s %10.3f %10.1f %10.6f %10.6f %10.6f %10.6f %10s\n",
			j.id, m1(j), m2(j), sR, sI, hReq, eI, gap)
	}
	j0 := joints[0]
	dtNeed := 2 * (budget - sQ - m2(j0)*hDense*hDense/8) / m1(j0)
	fmt.Printf("J0 让步长满足加密档：步长 <= %.6f s（帧率 >= %.1f fps）\n", dtNeed, 1/dtNeed)
	sR120 := m1(j0) / 240
	fmt.Printf("步长取 1/120 后：s取整=%.6f, s插值=%.6f（加密档实际 e插值=%.6f，可容纳）\n",
		sR120, budget-sQ-sR120, interpErr(j0, hDense))

	fmt.Println("\n== 逐组比对：份额 vs 实际（工作点 bits=16, h=加密档, 步长=1/60）==")
	fmt.Printf("%-4s %10s %10s %10s %10s | %10s %10s %10s %10s\n",
		"关节", "份额量化", "份额插值", "份额取整", "份额合计", "实际量化", "实际插值", "实际取整", "实际总max")
	for _, j := range joints {
		sR := m1(j) * evalDt / 2
		sI := budget - sQ - sR
		eQ := quantErr(j, hDense, evalDt, bitsStd)
		eI := interpErr(j, hDense)
		eR := roundErr(j, hDense, evalDt, bitsStd, false)
		exact := buildKeys(j, hDense, 0, false, 0, false)
		full := buildKeys(j, hDense, evalDt, true, bitsStd, true)
		tot := maxOverFrames(func(t float64) float64 { return sample(full, t) - theta(j, t) })
		_ = exact
		fmt.Printf("%-4s %10.6f %10.6f %10.6f %10.6f | %10.6f %10.6f %10.6f %10.6f\n",
			j.id, sQ, sI, sR, sQ+sI+sR, eQ, eI, eR, tot)
	}

	// 主表：工作点（16 位、线性、加密档、步长 1/60）下逐帧逐关节的目标角/实测角/偏差来源。
	if err := os.MkdirAll(filepath.Join("build", "deviation"), 0o755); err != nil {
		panic(err)
	}
	f, err := os.Create(filepath.Join("build", "deviation", "frames.csv"))
	if err != nil {
		panic(err)
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	w.Write([]string{"帧号", "关节名", "目标角", "实测角", "偏差来源"})
	type excerpt struct {
		joint, frame int
	}
	var excerpts []excerpt
	for ji, j := range joints {
		exact := buildKeys(j, hDense, 0, false, 0, false)
		snap := buildKeys(j, hDense, evalDt, true, bitsStd, false)
		full := buildKeys(j, hDense, evalDt, true, bitsStd, true)
		bestTot, bestFrame := 0.0, 0
		for i := 0; i <= nFrame; i++ {
			t := float64(i) * evalDt
			tg := theta(j, t)
			se := sample(exact, t)
			ss := sample(snap, t)
			sf := sample(full, t)
			eQ := math.Abs(sf - ss)
			eI := math.Abs(se - tg)
			eR := math.Abs(ss - se)
			tot := math.Abs(sf - tg)
			src, v := "量化", eQ
			if eI > v {
				src, v = "插值", eI
			}
			if eR > v {
				src, v = "取整", eR
			}
			w.Write([]string{
				strconv.Itoa(i),
				j.id + " " + j.name,
				strconv.FormatFloat(tg, 'f', 6, 64),
				strconv.FormatFloat(sf, 'f', 6, 64),
				fmt.Sprintf("%s(%.4f°)", src, v),
			})
			if tot > bestTot {
				bestTot, bestFrame = tot, i
			}
		}
		excerpts = append(excerpts, excerpt{ji, bestFrame})
	}
	fmt.Println("\n== 主表已写出 build/deviation/frames.csv（244 行）==")
	for _, e := range excerpts {
		fmt.Printf("%s 总偏差最大帧: %d\n", joints[e.joint].id, e.frame)
	}
}
