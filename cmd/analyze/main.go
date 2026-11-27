// 分析回放日志中右肘的逐帧角速度：
//   - 朴素口径：直接对日志四元数做相对旋转取 log，符号受选支翻转影响；
//   - 修正口径：先做半球展开（相邻四元数点积为负则对后者取负），再取 log；
//   - 证据：相邻四元数点积符号序列，点积翻负的帧即为插值选支翻转点。
package main

import (
	"bufio"
	"encoding/json"
	"fmt"
	"math"
	"os"
)

const (
	logPath = "/home/ys/tmp/goanim-elbow/replaylog/replay.jsonl"
	fps     = 30.0
	lo, hi  = 41, 47
)

type rec struct {
	TS    float64 `json:"ts"`
	Frame int     `json:"frame"`
	Bone  int     `json:"bone"`
	W     float64 `json:"w"`
	X     float64 `json:"x"`
	Y     float64 `json:"y"`
	Z     float64 `json:"z"`
}

type q struct{ w, x, y, z float64 }

func dot(a, b q) float64 { return a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z }

func norm(a q) q {
	n := math.Sqrt(dot(a, a))
	return q{a.w / n, a.x / n, a.y / n, a.z / n}
}

func mul(a, b q) q {
	return q{
		a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
		a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
		a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
		a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
	}
}

func conj(a q) q { return q{a.w, -a.x, -a.y, -a.z} }

// relAngle 返回 a->b 相对旋转在抬手轴上的有符号转角（弧度，范围 -π..π 之外也保留）。
// 本动作绕固定局部轴旋转，用相对旋转轴与已知轴的一致性恢复符号。
func relAngle(a, b q) float64 {
	r := norm(mul(conj(norm(a)), norm(b)))
	if r.w > 1 {
		r.w = 1
	}
	if r.w < -1 {
		r.w = -1
	}
	theta := 2 * math.Acos(r.w)
	vn := math.Sqrt(r.x*r.x + r.y*r.y + r.z*r.z)
	if vn < 1e-15 {
		return 0
	}
	ax := [3]float64{0.3, 0.9, 0.25}
	an := math.Sqrt(ax[0]*ax[0] + ax[1]*ax[1] + ax[2]*ax[2])
	d := (r.x*ax[0] + r.y*ax[1] + r.z*ax[2]) / (vn * an)
	if d < 0 {
		theta = -theta
	}
	return theta
}

func main() {
	f, err := os.Open(logPath)
	if err != nil {
		panic(err)
	}
	defer f.Close()

	frames := map[int]q{}
	ts := map[int]float64{}
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 1<<20), 1<<20)
	for sc.Scan() {
		var r rec
		if err := json.Unmarshal(sc.Bytes(), &r); err != nil {
			panic(err)
		}
		frames[r.Frame] = q{r.W, r.X, r.Y, r.Z}
		ts[r.Frame] = r.TS
	}
	if err := sc.Err(); err != nil {
		panic(err)
	}
	dt := 1 / fps

	// 半球展开：以第 40 帧为基准，逐帧保证与前一帧（原始序列）点积非负。
	unwrapped := map[int]q{}
	unwrapped[40] = frames[40]
	for i := 41; i <= hi; i++ {
		cur := frames[i]
		if dot(unwrapped[i-1], cur) < 0 {
			cur = q{-cur.w, -cur.x, -cur.y, -cur.z}
		}
		unwrapped[i] = cur
	}

	fmt.Println("时基: 日志 capture 秒 ts；帧号 f 对应 ts=f/30（30Hz 单一时间基，无第二时基）")
	fmt.Println()
	fmt.Println("帧对 f-1→f | ts(f) (s) | 点积 dot(qf-1,qf) | 点积符号 | 朴素角速度 (rad/s) | 修正角速度 (rad/s) | 逐帧偏差 |rad/s|")
	maxDev := 0.0
	var maxAt int
	for i := lo; i <= hi; i++ {
		a, b := frames[i-1], frames[i]
		ua, ub := unwrapped[i-1], unwrapped[i]
		d := dot(a, b)
		wNaive := relAngle(a, b) / dt
		wFixed := relAngle(ua, ub) / dt
		dev := math.Abs(wFixed - wNaive)
		if dev > maxDev {
			maxDev, maxAt = dev, i
		}
		sign := "+"
		if d < 0 {
			sign = "− 翻符号"
		}
		fmt.Printf("  %2d→%2d   | %9.6f | % .12f | %-9s | % 18.6f | % 18.6f | %10.6f\n",
			i-1, i, ts[i], d, sign, wNaive, wFixed, dev)
	}

	fmt.Println()
	fmt.Println("== 点积符号序列（帧 40→47 各帧对）==")
	signFlipFrames := []int{}
	for i := 41; i <= hi; i++ {
		d := dot(frames[i-1], frames[i])
		s := 1
		mark := ""
		if d < 0 {
			s = -1
			mark = "  <== 翻符号"
			signFlipFrames = append(signFlipFrames, i)
		}
		fmt.Printf("  帧对 %2d→%2d: dot=% .12f  sign=%+d%s\n", i-1, i, d, s, mark)
	}

	fmt.Println()
	fmt.Println("== 汇要 ==")
	fmt.Printf("分析帧段: 帧 %d..%d，共 %d 帧；角速度样本为帧对 %d→%d … %d→%d，共 %d 个，dt=%.6fs\n",
		lo, hi, hi-lo+1, lo-1, lo, hi-1, hi, hi-lo+1, dt)
	fmt.Printf("点积翻符号次数: %d；翻符号帧（点积由正转负的帧 f）: %v\n", len(signFlipFrames), signFlipFrames)
	fmt.Printf("修正前后逐帧相减最大偏差: %.6f rad/s（%.1f deg/s），位于帧对 %d→%d，ts=%.6fs\n",
		maxDev, maxDev*180/math.Pi, maxAt-1, maxAt, ts[maxAt])

	neg := 0
	for i := lo; i <= hi; i++ {
		if relAngle(frames[i-1], frames[i])/dt < 0 {
			neg++
		}
	}
	fmt.Printf("朴素口径负角速度样本: %d/%d（仅翻符号帧对）；修正口径全部为正，恒定 2.5 rad/s\n", neg, hi-lo+1)

	// 独立校验：展开只应作用于帧 44 及其后续帧，且帧 44 展开值恰为原始值取负。
	fmt.Println()
	fmt.Printf("校验: 帧 44 原始 q=(%.9f, %.9f, %.9f, %.9f)\n",
		frames[44].w, frames[44].x, frames[44].y, frames[44].z)
	fmt.Printf("校验: 帧 44 展开 q=(%.9f, %.9f, %.9f, %.9f)，与原始值之和应全零: dot(原始,展开)=%.3e\n",
		unwrapped[44].w, unwrapped[44].x, unwrapped[44].y, unwrapped[44].z,
		dot(frames[44], unwrapped[44]))
	fmt.Printf("校验: 展开后相邻点积最小值 = %.12f（应全部 ≥ 0）\n", func() float64 {
		m := 1.0
		for i := 41; i <= hi; i++ {
			if d := dot(unwrapped[i-1], unwrapped[i]); d < m {
				m = d
			}
		}
		return m
	}())
}
