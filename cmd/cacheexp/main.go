// cacheexp 是姿态缓存的实测驱动：构造慢/中/快三组连续动作，在 1000 与
// 4000 条两档缓存上逐帧查找，导出每帧的姿态差（度）与槽位帧龄，供离线
// 反解阈值与重放任意阈值下的命中率。
package main

import (
	"encoding/csv"
	"flag"
	"fmt"
	"math"
	"os"
	"path/filepath"

	"goanim/internal/model"
	"goanim/internal/posecache"
	"goanim/internal/quat"
)

// speedGroup 描述一组动作：degPerFrame 是每根骨骼每帧的平均角速度（度）。
// 三组分别代表慢、中、快动作，速度量级参考骨骼动画常见的逐帧旋转幅度。
type speedGroup struct {
	name        string
	degPerFrame float64
	seed        uint64
}

var groups = []speedGroup{
	{name: "slow", degPerFrame: 0.004, seed: 11},
	{name: "mid", degPerFrame: 0.012, seed: 23},
	{name: "fast", degPerFrame: 0.030, seed: 37},
}

var entrySizes = []int{1000, 4000}

const (
	bones  = 8
	frames = 24000
)

// lcg 确定性伪随机，保证实验可复现。
type lcg struct{ s uint64 }

func (r *lcg) next() uint64 {
	r.s = r.s*6364136223846793005 + 1442695040888963407
	return r.s
}

func (r *lcg) float64() float64 {
	return float64(r.next()>>11) / float64(uint64(1)<<53)
}

// genClip 生成“单调漂移 + 往复摆动”的混合动作：每根骨骼绕固定轴先做缓慢的
// 单向旋转（漂移），再叠加一个周期 500~900 帧的正弦摆动。漂移保证姿态差随
// 帧龄单调右移、命中率随缓存条数下降；摆动让姿态差分布连续、阈值随动作快慢
// 严格递增。整体快慢只由 g.degPerFrame 缩放，最快组在 4000 帧内旋转不到
// 半圈，不发生短弧夹角卷绕。
func genClip(g speedGroup) []model.Pose {
	rng := lcg{s: g.seed}
	type bone struct {
		axis   [3]float64
		drift  float64
		amp    float64
		omega  float64
		phase  float64
		jitter float64
		noise  float64
	}
	bs := make([]bone, bones)
	for i := range bs {
		v := [3]float64{rng.float64()*2 - 1, rng.float64()*2 - 1, rng.float64()*2 - 1}
		n := math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
		axis := [3]float64{v[0] / n, v[1] / n, v[2] / n}
		drift := g.degPerFrame * (0.7 + 0.6*rng.float64()) * math.Pi / 180.0
		if rng.float64() < 0.5 {
			drift = -drift
		}
		bs[i] = bone{
			axis:   axis,
			drift:  drift,
			amp:    (5 + 10*rng.float64()) * math.Pi / 180,
			omega:  2 * math.Pi / (500 + 400*rng.float64()),
			phase:  rng.float64() * 2 * math.Pi,
			jitter: 0.5 * g.degPerFrame * math.Pi / 180,
		}
	}
	poses := make([]model.Pose, frames)
	accum := make([]float64, bones)
	for f := 0; f < frames; f++ {
		p := model.NewPose(bones)
		for i := range bs {
			bs[i].noise = 0.8*bs[i].noise + 0.2*(rng.float64()*2-1)
			accum[i] += bs[i].drift
			angle := accum[i] +
				bs[i].amp*math.Sin(bs[i].omega*float64(f)+bs[i].phase) +
				bs[i].jitter*bs[i].noise
			p.Rot[i] = quat.AxisAngle(bs[i].axis, angle)
		}
		poses[f] = p
	}
	return poses
}

// run 在指定缓存条数上逐帧查找。阈值取 +Inf，仅用于记录全部姿态差，
// 命中与否放到离线分析中按任意阈值重放。
func run(poses []model.Pose, entries int, path string) error {
	c, err := posecache.New(entries, math.Inf(1))
	if err != nil {
		return err
	}
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	if err := w.Write([]string{"frame", "slot_age", "angle_deg"}); err != nil {
		return err
	}
	lastSeen := make([]int, entries)
	for frame := 0; frame < len(poses); frame++ {
		idx := frame % entries
		age := -1
		if frame >= entries {
			age = frame - lastSeen[idx]
		}
		_, angle := c.Lookup(frame, poses[frame])
		lastSeen[idx] = frame
		if frame == 0 {
			continue // 首轮空槽，没有可比较的缓存姿态
		}
		if err := w.Write([]string{
			fmt.Sprintf("%d", frame),
			fmt.Sprintf("%d", age),
			fmt.Sprintf("%.9f", angle),
		}); err != nil {
			return err
		}
	}
	return nil
}

func main() {
	out := flag.String("out", "experiments/data", "CSV 输出目录")
	flag.Parse()
	if err := os.MkdirAll(*out, 0o755); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	for _, g := range groups {
		poses := genClip(g)
		for _, n := range entrySizes {
			path := filepath.Join(*out, fmt.Sprintf("angles_%s_n%d.csv", g.name, n))
			if err := run(poses, n, path); err != nil {
				fmt.Fprintln(os.Stderr, err)
				os.Exit(1)
			}
			fmt.Printf("wrote %s (%d frames, %d bones, %.2f deg/frame)\n",
				path, frames, bones, g.degPerFrame)
		}
	}
}
