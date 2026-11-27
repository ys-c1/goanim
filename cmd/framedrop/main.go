// Command framedrop 验证丢帧对采样结果的影响，见 docs/frame-drop.md。
//
// 第一部分：单调区间内删除中间关键帧采样不变，转角变号区间内删除则改变。
// 第二部分：保持（hold）语义下丢 k 帧的最大姿态偏差为 k·ω，与允许偏差 ε
// 比对，验证可安全跳过的最大帧数 N_max = ⌊ε/ω⌋。
package main

import (
	"flag"
	"fmt"
	"math"
	"os"

	"goanim/api"
	"goanim/internal/quat"
)

const fps = 30.0 // 帧率，仅用于把帧号换算成时间戳

// axisAngle 构造绕单位轴 (x,y,z) 旋转 deg 度的四元数。
func axisAngle(x, y, z, deg float64) quat.Q {
	n := math.Sqrt(x*x + y*y + z*z)
	half := deg * math.Pi / 360
	s := math.Sin(half) / n
	return quat.Q{W: math.Cos(half), X: x * s, Y: y * s, Z: z * s}
}

// spinPose 让所有骨骼取同一旋转。
func spinPose(bones int, q quat.Q) api.Pose {
	p := api.NewPose(bones)
	for i := range p.Rot {
		p.Rot[i] = q
	}
	return p
}

// spinClip 生成 frames+1 个关键帧的剪辑，第 i 帧相对前一帧绕固定轴
// 转 sign(i)*deg 度；sign 恒正即单调。
func spinClip(bones, frames int, deg float64, sign func(i int) float64) api.Clip {
	keys := make([]api.Key, frames+1)
	total := 0.0
	keys[0] = api.Key{Time: 0, Pose: spinPose(bones, quat.Identity())}
	for i := 1; i <= frames; i++ {
		total += sign(i) * deg
		keys[i] = api.Key{Time: float64(i) / fps, Pose: spinPose(bones, axisAngle(0, 1, 0, total))}
	}
	return api.Clip{Keys: keys}
}

// dropKeys 返回删除第 from..to 帧（保留区间端点）后的剪辑。
func dropKeys(c api.Clip, from, to int) api.Clip {
	keys := make([]api.Key, 0, len(c.Keys)-(to-from+1))
	keys = append(keys, c.Keys[:from]...)
	keys = append(keys, c.Keys[to+1:]...)
	return api.Clip{Keys: keys}
}

// poseAngle 返回两个姿态间所有骨骼旋转夹角的最大值（度）。
// quat.Angle 是四元数在 S³ 上的大圆角，等于旋转角的一半，故乘 2。
func poseAngle(a, b api.Pose) float64 {
	m := 0.0
	for j := range a.Rot {
		if d := quat.Angle(a.Rot[j], b.Rot[j]); d > m {
			m = d
		}
	}
	return 2 * m * 180 / math.Pi
}

// checkSkip 验证命题：单调区间删中间帧采样不变，变号区间删则改变。
func checkSkip(opt api.Options) error {
	const frames = 20
	cases := []struct {
		name string
		c    api.Clip
	}{
		{"单调区间(每帧+5°)", spinClip(opt.Bones, frames, 5, func(int) float64 { return 1 })},
		{"变号区间(先+5°后-5°)", spinClip(opt.Bones, frames, 5, func(i int) float64 {
			if i <= 10 {
				return 1
			}
			return -1
		})},
	}
	for _, tc := range cases {
		skipped := dropKeys(tc.c, 5, 14) // 删第 5..14 帧，保留端点帧 4 与 15
		t0, t1 := tc.c.Keys[4].Time, tc.c.Keys[15].Time
		maxDev := 0.0
		for s := 0; s <= 100; s++ {
			t := t0 + (t1-t0)*float64(s)/100
			full, err := api.Sample(tc.c, t, opt)
			if err != nil {
				return err
			}
			skip, err := api.Sample(skipped, t, opt)
			if err != nil {
				return err
			}
			if d := poseAngle(full, skip); d > maxDev {
				maxDev = d
			}
		}
		fmt.Printf("  %s 删 10 个中间关键帧: 最大偏差 %.6f°\n", tc.name, maxDev)
	}
	return nil
}

// dropDev 模拟播放器从第 s 帧起连续丢 k 帧（这些时刻复用第 s-1 帧的渲染
// 结果），返回被丢区间内与不丢帧序列在同一时间戳上的最大姿态偏差（度）。
func dropDev(c api.Clip, opt api.Options, s, k int) (float64, error) {
	held, err := api.Sample(c, c.Keys[s-1].Time, opt)
	if err != nil {
		return 0, err
	}
	maxDev := 0.0
	for i := s; i < s+k; i++ {
		truth, err := api.Sample(c, c.Keys[i].Time, opt)
		if err != nil {
			return 0, err
		}
		if d := poseAngle(held, truth); d > maxDev {
			maxDev = d
		}
	}
	return maxDev, nil
}

func main() {
	fs := flag.NewFlagSet("framedrop", flag.ContinueOnError)
	tol := fs.Float64("tol", 10, "允许偏差 ε（度）")
	bones := fs.Int("bones", 4, "骨骼数")
	if err := fs.Parse(os.Args[1:]); err != nil {
		os.Exit(2)
	}
	opt := api.Options{Bones: *bones, Interp: "linear", Epsilon: 1e-6}

	fmt.Printf("允许偏差 ε = %.1f°，帧率 %.0f fps，骨骼 %d 根\n", *tol, fps, *bones)

	fmt.Println("[1] 单调性验证（删除区间内全部中间关键帧后与原剪辑比对）")
	if err := checkSkip(opt); err != nil {
		fmt.Fprintln(os.Stderr, "check failed:", err)
		os.Exit(1)
	}

	fmt.Println("[2] 丢帧比对（保持语义，与不丢帧序列按源时间戳对齐比对）")
	const frames = 40
	for _, w := range []float64{2, 5, 10} {
		nmax := int(math.Floor(*tol / w))
		c := spinClip(*bones, frames, w, func(int) float64 { return 1 })
		fmt.Printf("单帧转角 ω=%.0f°: N_max=⌊ε/ω⌋=%d\n", w, nmax)
		for _, k := range []int{nmax, nmax + 1, nmax + 2} {
			if k < 1 {
				fmt.Printf("  丢 %d 帧: 无意义（N_max<1，任何丢帧都超阈值）\n", k)
				continue
			}
			dev, err := dropDev(c, opt, frames/2, k)
			if err != nil {
				fmt.Fprintln(os.Stderr, "sample failed:", err)
				os.Exit(1)
			}
			mark := ""
			if dev > *tol+1e-6 { // 恰达阈值不算超，留浮点余量
				mark = "  超阈值"
			}
			fmt.Printf("  丢 %d 帧: 最大偏差 %6.2f°%s\n", k, dev, mark)
		}
	}
}
