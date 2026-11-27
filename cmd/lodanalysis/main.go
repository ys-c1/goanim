// lodanalysis 量化高/低精度动画的屏幕空间像素误差，并比对解析切换距离与实测切换距离。
//
// 高精度剪辑用 linear slerp 采样，低精度剪辑用 step（保持上一关键帧）采样，
// 两者关键帧完全相同，唯一差别就是采样精度。
//
// 输出三张表：
//   - error_source.csv  世界空间误差源（旋转角 δ 与 FK 线位移 Δ）
//   - sweep.csv         逐距离实测像素误差 + 两个近轴解析模型
//   - switch.csv        三组 FOV × 两档画幅的切换距离对照，标记切早的组
package main

import (
	"encoding/csv"
	"flag"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strconv"

	"goanim/api"
	"goanim/internal/lod"
	"goanim/internal/quat"
)

// 三个视场角（度）与两档画幅（竖直像素数）。
var fovDegs = []float64{30, 60, 90}
var heights = []float64{1080, 2160}

const (
	bones   = 4
	boneLen = 0.4
	keys    = 8
	period  = 1.0
	samples = 256 // 每个周期的精细采样网格
	tolPx   = 1.0 // 允许的屏幕像素误差阈值
	outDir  = "artifacts/lod"
)

// posePair 是同一时刻高/低精度两套位姿及其 FK 关节。
type posePair struct {
	hi, lo   api.Pose
	hiJ, loJ []lod.Joint
}

func main() {
	root := flag.String("out", outDir, "输出目录")
	flag.Parse()
	if err := run(*root); err != nil {
		fmt.Fprintln(os.Stderr, "lodanalysis failed:", err)
		os.Exit(1)
	}
}

func run(dir string) error {
	if err := os.MkdirAll(dir, 0o755); err != nil {
		return err
	}
	hiClip, loClip := buildClips()
	hiOpt := api.DefaultOptions()
	loOpt := api.DefaultOptions()
	loOpt.Interp = "step" // 低精度：保持上一关键帧，不做 slerp
	origin := [3]float64{}

	// 1) 全时刻采样高/低位姿，逐骨骼算旋转角误差，并做 FK。
	grid := make([]posePair, samples)
	deltaAng := 0.0 // 最大逐骨骼旋转角误差（角度口径）
	worstAngS := 0  // 最大转角所在时刻
	worstDispS := 0 // 最大 FK 世界线位移所在时刻
	maxDisp := -1.0
	for s := 0; s < samples; s++ {
		t := period * float64(s) / float64(samples)
		hi, err := api.Sample(hiClip, t, hiOpt)
		if err != nil {
			return err
		}
		lo, err := api.Sample(loClip, t, loOpt)
		if err != nil {
			return err
		}
		hiJ := lod.ForwardKinematics(origin, hi.Rot, boneLen)
		loJ := lod.ForwardKinematics(origin, lo.Rot, boneLen)
		grid[s] = posePair{hi, lo, hiJ, loJ}
		for b := range hi.Rot {
			if a := quat.Angle(hi.Rot[b], lo.Rot[b]); a > deltaAng {
				deltaAng, worstAngS = a, s
			}
		}
		// FK 跨骨骼累积旋转，链端位移取决于整段位姿构型而非单骨骼瞬时转角，
		// 故最坏屏幕误差工况按最大世界线位移选取（更保守）。
		if d := lod.WorldDisplacement(hiJ, loJ); d > maxDisp {
			maxDisp, worstDispS = d, s
		}
	}

	// 2) 最坏线位移时刻的两套关节作为 FK/投影分析的保守工况。
	// 角度口径仍用全时刻最大转角 δ（与具体时刻无关的纯旋转量）。
	wp := grid[worstDispS]
	deltaPos := lod.WorldDisplacement(wp.hiJ, wp.loJ)
	// 相机置于角色脚底高度、水平前视，链顶（高约 1.6）相对主光线有可观
	// 仰角，模拟地面机位这种离轴最显著、透视非线性最强的严苛工况。
	camY := 0.0
	// 全时刻位姿包络：每个距离的误差取所有时刻最大值，避免单帧选择偏差。
	allPoses := make([][2][]lod.Joint, len(grid))
	for i, pr := range grid {
		allPoses[i] = [2][]lod.Joint{pr.hiJ, pr.loJ}
	}
	fmt.Printf("最大转角时刻 t=%.4f（δ 口径）；最大 FK 线位移时刻 t=%.4f（投影工况）\n",
		period*float64(worstAngS)/samples, period*float64(worstDispS)/samples)
	fmt.Printf("世界空间误差源：旋转角 δ=%.6f rad (%.4f°)，保守 FK 线位移 Δ=%.6f\n",
		deltaAng, deltaAng*180/math.Pi, deltaPos)

	if err := writeErrorSource(filepath.Join(dir, "error_source.csv"), grid); err != nil {
		return err
	}
	if err := writeSweep(filepath.Join(dir, "sweep.csv"), allPoses, deltaAng, camY); err != nil {
		return err
	}
	// 固定代表位姿的平滑残差曲线（物理趋势），与包络工作点分开。
	if err := writeResidualCurve(filepath.Join(dir, "residual_curve.csv"), wp, camY); err != nil {
		return err
	}
	if err := writeSwitchTable(filepath.Join(dir, "switch.csv"), allPoses, deltaAng, camY); err != nil {
		return err
	}
	return nil
}

// buildClips 构造关键帧相同、仅采样方式不同的高/低精度剪辑。
// 旋转取斜轴（非坐标轴）四元数，避免退化并让 FK 链在多个方向产生位移。
func buildClips() (hi, lo api.Clip) {
	ks := make([]api.Key, keys+1)
	for k := 0; k <= keys; k++ {
		p := api.NewPose(bones)
		for b := range p.Rot {
			phase := float64(b) * 0.7 // 每根骨骼相位错开，幅度一致
			ang := 0.30 * math.Sin(2*math.Pi*float64(k)/keys+phase)
			p.Rot[b] = axisAngle([3]float64{0.55, 0.65, 0.52}, ang)
		}
		ks[k] = api.Key{Time: period * float64(k) / keys, Pose: p}
	}
	hi = api.Clip{Loop: true, Keys: ks}
	lo = hi // 共享关键帧；区别只在采样 Interp
	return hi, lo
}

func axisAngle(axis [3]float64, ang float64) quat.Q {
	n := math.Sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2])
	h := ang / 2
	s := math.Sin(h)
	return quat.Q{
		W: math.Cos(h),
		X: axis[0] / n * s,
		Y: axis[1] / n * s,
		Z: axis[2] / n * s,
	}.Normalize()
}

// writeErrorSource 记录每个采样时刻的角度误差与线位移，供核对两者取最大的时刻一致。
func writeErrorSource(path string, grid []posePair) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	if err := w.Write([]string{"t", "max_bone_angle_rad", "world_displacement"}); err != nil {
		return err
	}
	for s, pr := range grid {
		maxA := 0.0
		for b := range pr.hi.Rot {
			if a := quat.Angle(pr.hi.Rot[b], pr.lo.Rot[b]); a > maxA {
				maxA = a
			}
		}
		if err := w.Write([]string{
			strconv.FormatFloat(period*float64(s)/samples, 'f', 5, 64),
			strconv.FormatFloat(maxA, 'f', 8, 64),
			strconv.FormatFloat(lod.WorldDisplacement(pr.hiJ, pr.loJ), 'f', 8, 64),
		}); err != nil {
			return err
		}
	}
	return nil
}

// writeSweep 输出逐距离的全时刻包络像素误差与近轴解析模型，供画图与单调性核对。
//
//	measured_px   完整透视除法在所有时刻上的最大值（保留宽视场/离轴非线性）
//	paraxial_px   一阶近轴投影在所有时刻上的最大值（横向+纵深分量，按 1/d 衰减）
//	angle_px      纯角度口径 fδ/d，只反映旋转角、不含骨骼尺寸
func writeSweep(path string, poses [][2][]lod.Joint, deltaAng, camY float64) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	if err := w.Write([]string{
		"fov_deg", "height_px", "distance",
		"measured_px", "paraxial_px", "angle_px",
	}); err != nil {
		return err
	}
	for _, fov := range fovDegs {
		for _, h := range heights {
			cam := lod.Camera{FOV: fov * math.Pi / 180, HeightPx: h}
			for _, d := range distances() {
				meas := cam.EnvelopeMeasuredError(poses, camY, d)
				para := cam.EnvelopeParaxialError(poses, camY, d)
				ang := cam.PixelError(deltaAng, d)
				if err := w.Write([]string{
					strconv.Itoa(int(fov)),
					strconv.Itoa(int(h)),
					strconv.FormatFloat(d, 'f', 3, 64),
					strconv.FormatFloat(meas, 'f', 6, 64),
					strconv.FormatFloat(para, 'f', 6, 64),
					strconv.FormatFloat(ang, 'f', 6, 64),
				}); err != nil {
					return err
				}
			}
		}
	}
	return nil
}

// writeResidualCurve 对固定代表位姿导出平滑的相对残差随距离曲线。
// 残差比与焦距无关，故只用一台相机；这是单一位姿的真实物理趋势，
// 区别于 sweep.csv 里跨时刻取最大的包络值。
func writeResidualCurve(path string, wp posePair, camY float64) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	if err := w.Write([]string{"distance", "residual"}); err != nil {
		return err
	}
	cam := lod.Camera{FOV: math.Pi / 3, HeightPx: 1080} // 焦距在比值里约掉
	for _, d := range distances() {
		r := cam.ResidualRatio(wp.hiJ, wp.loJ, camY, d) - 1
		if err := w.Write([]string{
			strconv.FormatFloat(d, 'f', 3, 64),
			strconv.FormatFloat(r, 'f', 8, 64),
		}); err != nil {
			return err
		}
	}
	return nil
}

// writeSwitchTable 输出全时刻包络上的切换距离对照。
//
//	d_angle     纯角度近轴反解 fδ/tol（教学基准，不含骨骼尺寸/纵深）
//	d_paraxial  一阶近轴包络反解（与实测同 FK 几何，线性 1/d 预测）
//	d_measured  完整透视包络实测反解（二分，含宽视场非线性）
//	residual    在 d_paraxial 处的包络相对非线性残差 = 实测/近轴 - 1
//
// 残差与焦距无关（实测、近轴同乘 f，相除约掉），只由离轴几何决定。
// 但各 FOV 的切换距离不同：90° 焦距小、d* 近、离轴角大，残差最大；
// 30° d* 远、离轴角小，残差最小。残差超 0.2% 意味着在 d_paraxial 处
// 实测误差仍高于阈值、按近轴公式设定会提前切换，标记 early_switch=YES。
func writeSwitchTable(path string, poses [][2][]lod.Joint, deltaAng, camY float64) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	if err := w.Write([]string{
		"fov_deg", "height_px", "focal_px",
		"d_angle", "d_paraxial", "d_measured",
		"residual_at_paraxial", "early_switch",
	}); err != nil {
		return err
	}
	const residualFloor = 0.001 // 0.1%：近轴近似可接受上限（千分之一工程容差）
	for _, fov := range fovDegs {
		for _, h := range heights {
			cam := lod.Camera{FOV: fov * math.Pi / 180, HeightPx: h}
			dAngle := cam.SwitchDistance(deltaAng, tolPx)
			dPara := cam.EnvelopeParaxialSwitchDistance(poses, camY, tolPx)
			dMeas := cam.EnvelopeMeasuredSwitchDistance(poses, camY, tolPx)
			// 在该配置自身的近轴切换距离处评估包络非线性残差。
			residual := cam.EnvelopeResidualAt(poses, camY, dPara)
			early := "no"
			if residual > residualFloor {
				early = "YES"
			}
			if err := w.Write([]string{
				strconv.Itoa(int(fov)),
				strconv.Itoa(int(h)),
				strconv.FormatFloat(cam.FocalPx(), 'f', 3, 64),
				strconv.FormatFloat(dAngle, 'f', 4, 64),
				strconv.FormatFloat(dPara, 'f', 4, 64),
				strconv.FormatFloat(dMeas, 'f', 4, 64),
				strconv.FormatFloat(residual, 'f', 6, 64),
				early,
			}); err != nil {
				return err
			}
		}
	}
	return nil
}

// distances 给出对数分布的扫描距离，覆盖三个 FOV 的切换点。
func distances() []float64 {
	var out []float64
	for d := 1.0; d <= 5000.0; d *= 1.18 {
		out = append(out, d)
	}
	return out
}
