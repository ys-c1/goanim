// phaseexp 验证两段循环跑姿直接混合与相位对齐混合的相位错位。
//
// 约定：
//   - 同一周期步态 G(phi)，phi∈[0,1)；片段1时长 T1=N*dt，输出窗口为其一整个循环
//   - 时长比 r=T1/T2=p/q（既约）；窗口内片段2相位头走过 r 个循环
//   - j=r*i 是片段2展开时间线上的相位位置（以输出帧长 dt 为单位），
//     对应采样时刻 tau_i=j*T2/(rN)=i*T2/N；整数帧量化即对 j 取整
//   - A 组直接混合：两段都在墙钟 t_i=i*dt 采样（循环回绕）
//   - B 组相位对齐：片段2在 tau_i=(i/N)*T2 采样，相位映射 j=r*i
//   - 姿态差取各骨骼四元数夹角（弧度）的逐帧最大值
package main

import (
	"encoding/json"
	"fmt"
	"math"
	"os"
	"path/filepath"

	"goanim/api"
	"goanim/internal/quat"
)

const (
	bones = 4
	n     = 12          // 输出窗口帧数 N
	dt    = 1.0 / 30.0  // 帧长 Δt（秒）
	keys  = 256         // 每周期关键帧数，密集到线性插值误差可忽略
	amp   = math.Pi / 6 // 摆角幅度 30°
)

// axisAngle 由转轴与转角构造单位四元数。
func axisAngle(axis [3]float64, theta float64) quat.Q {
	h := theta / 2
	s := math.Sin(h)
	return quat.Q{W: math.Cos(h), X: axis[0] * s, Y: axis[1] * s, Z: axis[2] * s}
}

// gait 是四段骨骼的周期跑姿基准，phi 为周期相位（任意实数，内部按 1 回绕）。
func gait(phi float64) api.Pose {
	phi -= math.Floor(phi)
	t := 2 * math.Pi * phi
	p := api.NewPose(bones)
	p.Rot[0] = axisAngle([3]float64{1, 0, 0}, amp*math.Sin(t))
	p.Rot[1] = axisAngle([3]float64{0, 1, 0}, amp*math.Sin(t+math.Pi/2))
	p.Rot[2] = axisAngle([3]float64{0, 0, 1}, amp*math.Sin(2*t))
	d := 1 / math.Sqrt2
	p.Rot[3] = axisAngle([3]float64{d, d, 0}, amp*math.Sin(t-math.Pi/2))
	return p
}

// buildClip 用密集关键帧表示时长 T 的循环步态片段。
func buildClip(T float64) api.Clip {
	ks := make([]api.Key, 0, keys+1)
	for u := 0; u <= keys; u++ {
		ks = append(ks, api.Key{Time: T * float64(u) / keys, Pose: gait(float64(u) / keys)})
	}
	return api.Clip{Loop: true, Keys: ks}
}

// poseDist 返回两姿态间各骨骼短弧夹角的最大值（弧度）。
func poseDist(a, b api.Pose) float64 {
	m := 0.0
	for j := 0; j < bones; j++ {
		if d := quat.Angle(a.Rot[j], b.Rot[j]); d > m {
			m = d
		}
	}
	return m
}

func mean(xs []float64) float64 {
	s := 0.0
	for _, x := range xs {
		s += x
	}
	return s / float64(len(xs))
}

type group struct {
	Name string
	P, Q int
}

type frameMetric struct {
	InputPairMax []float64 `json:"input_pair_max_rad"`
	BlendRefMax  []float64 `json:"blend_vs_ref_max_rad"`
}

type groupResult struct {
	Group         string       `json:"group"`
	R             float64      `json:"r"`
	P             int          `json:"p"`
	Q             int          `json:"q"`
	DenomDividesN bool         `json:"denom_divides_n"`
	DirectFrames  float64      `json:"direct_residual_frames"`
	DirectCycles  float64      `json:"direct_residual_cycles"`
	DirectTimeS   float64      `json:"direct_residual_seconds"`
	AlignedFrames float64      `json:"aligned_closure_residual_frames"`
	AlignedTimeS  float64      `json:"aligned_closure_residual_seconds"`
	AlignedCycles float64      `json:"aligned_closure_residual_cycles"`
	SlopeIndex    [2]float64   `json:"phase_slope_index_direct_to_aligned"`
	SlopeTime     [2]float64   `json:"phase_slope_time_direct_to_aligned"`
	A             frameMetric  `json:"A_direct"`
	B             frameMetric  `json:"B_aligned"`
	BSnapped      *frameMetric `json:"B_aligned_integer_snapped,omitempty"`
	SnapMaxGap    float64      `json:"snap_max_phase_gap_cycles,omitempty"`
}

func run(g group) groupResult {
	r := float64(g.P) / float64(g.Q)
	t1 := n * dt
	t2 := t1 / r
	c1, c2 := buildClip(t1), buildClip(t2)
	opt := api.DefaultOptions()

	res := groupResult{
		Group: g.Name, R: r, P: g.P, Q: g.Q,
		DenomDividesN: n%g.Q == 0,
		DirectFrames:  frac(r) * n,
		DirectCycles:  frac(r),
		DirectTimeS:   frac(r) * n * dt,
		SlopeIndex:    [2]float64{1, r},
		SlopeTime:     [2]float64{1, 1 / r},
	}

	// 对齐组端点闭合残差：j(N)=rN 落在整数帧网格上的欠口，
	// 单位为输出帧；折成时间乘 dt，折成片段2周期再除以 rN。
	jEnd := r * n
	rem := math.Mod(jEnd, 1) // {rN}=(pN mod q)/q，输出帧单位
	if rem != 0 {
		res.AlignedFrames = rem
		res.AlignedTimeS = rem * dt
		res.AlignedCycles = rem / jEnd
	}

	for i := 0; i < n; i++ {
		wall := float64(i) * dt
		p1, err := api.Sample(c1, wall, opt)
		must(err)

		// A 组：片段2按墙钟直接采样
		p2Direct, err := api.Sample(c2, wall, opt)
		must(err)
		// B 组：片段2按相位匹配时刻采样
		p2Aligned, err := api.Sample(c2, float64(i)/n*t2, opt)
		must(err)

		mA, err := api.Blend([]api.Pose{p1, p2Direct}, []float64{0.5, 0.5}, opt)
		must(err)
		mB, err := api.Blend([]api.Pose{p1, p2Aligned}, []float64{0.5, 0.5}, opt)
		must(err)

		res.A.InputPairMax = append(res.A.InputPairMax, poseDist(p1, p2Direct))
		res.B.InputPairMax = append(res.B.InputPairMax, poseDist(p1, p2Aligned))
		res.A.BlendRefMax = append(res.A.BlendRefMax, poseDist(mA, p1))
		res.B.BlendRefMax = append(res.B.BlendRefMax, poseDist(mB, p1))

		// 整数帧取整实现：对对齐地址 j=r·i 取整后再换算成片段2上的真实时刻
		j := math.Round(r * float64(i))
		p2Snap, err := api.Sample(c2, j/jEnd*t2, opt)
		must(err)
		mS, err := api.Blend([]api.Pose{p1, p2Snap}, []float64{0.5, 0.5}, opt)
		must(err)
		if res.BSnapped == nil {
			res.BSnapped = &frameMetric{}
		}
		res.BSnapped.InputPairMax = append(res.BSnapped.InputPairMax, poseDist(p1, p2Snap))
		res.BSnapped.BlendRefMax = append(res.BSnapped.BlendRefMax, poseDist(mS, p1))
		if gap := math.Abs(r*float64(i)-j) / jEnd; gap > res.SnapMaxGap {
			res.SnapMaxGap = gap
		}
	}
	return res
}

func frac(x float64) float64 { return x - math.Floor(x) }

func must(err error) {
	if err != nil {
		panic(err)
	}
}

func main() {
	groups := []group{
		{Name: "G1", P: 3, Q: 2},
		{Name: "G2", P: 5, Q: 4},
		{Name: "G3", P: 8, Q: 5},
	}
	results := make([]groupResult, 0, len(groups))
	for _, g := range groups {
		results = append(results, run(g))
	}

	fmt.Printf("N=%d 帧, Δt=%.6fs, 窗口=%.4fs, 每周期 %d 关键帧, 摆角 %.0f°\n\n",
		n, dt, n*dt, keys, amp*180/math.Pi)
	for _, r := range results {
		cond := "满足 q|N，对齐残差=0"
		if !r.DenomDividesN {
			cond = fmt.Sprintf("不满足 q|N，端点残留 %.3f 帧 = %.5fs = %.5f 个片段2周期",
				r.AlignedFrames, r.AlignedTimeS, r.AlignedCycles)
		}
		fmt.Printf("=== %s  r=%d/%d=%.4f ===\n", r.Group, r.P, r.Q, r.R)
		fmt.Printf("  判定: %s\n", cond)
		fmt.Printf("  A 组错位 δA=%.3f 帧 = %.4fs = %.3f 周期\n",
			r.DirectFrames, r.DirectTimeS, r.DirectCycles)
		fmt.Printf("  相位映射斜率: 帧索引 %.3f → %.3f ; 时间 %.4f → %.4f\n",
			r.SlopeIndex[0], r.SlopeIndex[1], r.SlopeTime[0], r.SlopeTime[1])
		fmt.Printf("  A 直接混合: 逐帧姿态差 max=%.6f rad (%.4f°), mean=%.6f rad; 混合体距参考 max=%.6f rad\n",
			maxOf(r.A.InputPairMax), rad2deg(maxOf(r.A.InputPairMax)),
			mean(r.A.InputPairMax), maxOf(r.A.BlendRefMax))
		fmt.Printf("  B 对齐混合: 逐帧姿态差 max=%.6f rad (%.4f°), mean=%.6f rad; 混合体距参考 max=%.6f rad\n",
			maxOf(r.B.InputPairMax), rad2deg(maxOf(r.B.InputPairMax)),
			mean(r.B.InputPairMax), maxOf(r.B.BlendRefMax))
		if r.BSnapped != nil {
			fmt.Printf("  B 取整实现: 逐帧姿态差 max=%.6f rad (%.4f°); 混合体距参考 max=%.6f rad; 窗内最大取整相位缺口 %.5f 周期\n",
				maxOf(r.BSnapped.InputPairMax), rad2deg(maxOf(r.BSnapped.InputPairMax)),
				maxOf(r.BSnapped.BlendRefMax), r.SnapMaxGap)
		}
		fmt.Println()
	}

	out, err := json.MarshalIndent(results, "", "  ")
	must(err)
	path := filepath.Join("artifacts", "phaseexp_result.json")
	must(os.WriteFile(path, out, 0o644))
	fmt.Println("JSON 已写入", path)
}

func maxOf(xs []float64) float64 {
	m := xs[0]
	for _, x := range xs[1:] {
		if x > m {
			m = x
		}
	}
	return m
}

func rad2deg(x float64) float64 { return x * 180 / math.Pi }
