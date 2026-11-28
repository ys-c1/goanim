// Command penetration 复盘右臂穿躯干：逐帧最近距离、相对速度过零定位、姿态修正量，
// 以及几何判定与实际观感的逐组比对。
//
// 仓库本身不带动画资产，三组动作按同一套关键帧表确定性地重建：
// 每组 0.5 s 一张关键帧，关键帧之间交给内核 clip.Eval 的 slerp 采样（30 fps）。
// 距离单位一律为格，穿入判据是最近距离 < 0，容差取半格（0.5）。
package main

import (
	"encoding/csv"
	"encoding/json"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strconv"
	"strings"

	"goanim/api"
	"goanim/internal/quat"
)

const (
	fps      = 30.0
	duration = 20.0
	keyDt    = 0.5
	bones    = 4
	tol      = 0.5 // 容差：半格
	visThresh = 3  // 观感判据：重叠体素数达到该值算"看得见"
)

var opt = api.Options{Bones: bones, Interp: "linear", Epsilon: 1e-6}

// ---------------------------------------------------------------------------
// 场景几何（事故记录件），单位一律为格。
// 躯干是圆角长方体，右臂是三节胶囊；在躯干局部系里求距离。
// 局部坐标：骨盆原点，+x 角色右侧，+y 背后，+z 向上。
// ---------------------------------------------------------------------------

var (
	torsoHalfLocal = V3{4.00, 2.50, 9.00}
	torsoCenterLoc = V3{0.00, 0.00, 9.00}
	shoulderLocal  = V3{5.20, 0.00, 13.00}
	linkLen        = [3]float64{5.00, 4.00, 1.50} // 上臂、前臂、手
	linkRad        = [3]float64{1.00, 0.85, 0.80}
	torsoRadius    = 0.15
)

type V3 [3]float64

func (a V3) add(b V3) V3        { return V3{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }
func (a V3) sub(b V3) V3        { return V3{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func (a V3) scale(s float64) V3 { return V3{a[0] * s, a[1] * s, a[2] * s} }
func (a V3) dot(b V3) float64   { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
func (a V3) len() float64       { return math.Sqrt(a.dot(a)) }
func (a V3) unit() V3 {
	if n := a.len(); n > 0 {
		return a.scale(1 / n)
	}
	return V3{}
}
func (a V3) lerp(b V3, t float64) V3 { return a.add(b.sub(a).scale(t)) }

type M3 [9]float64

func (m M3) mulVec(v V3) V3 {
	return V3{
		m[0]*v[0] + m[1]*v[1] + m[2]*v[2],
		m[3]*v[0] + m[4]*v[1] + m[5]*v[2],
		m[6]*v[0] + m[7]*v[1] + m[8]*v[2],
	}
}
func (m M3) mul(n M3) M3 {
	var o M3
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			o[i*3+j] = m[i*3]*n[j] + m[i*3+1]*n[3+j] + m[i*3+2]*n[6+j]
		}
	}
	return o
}

func quatMat(q quat.Q) M3 {
	w, x, y, z := q.W, q.X, q.Y, q.Z
	return M3{
		1 - 2*(y*y+z*z), 2 * (x*y - z*w), 2 * (x*z + y*w),
		2 * (x*y + z*w), 1 - 2*(x*x+z*z), 2 * (y*z - x*w),
		2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2*(x*x+y*y),
	}
}

// sdLocal 躯干局部系下圆角盒的有符号距离。
func sdLocal(p V3) float64 {
	q := V3{
		math.Abs(p[0]-torsoCenterLoc[0]) - (torsoHalfLocal[0] - torsoRadius),
		math.Abs(p[1]-torsoCenterLoc[1]) - (torsoHalfLocal[1] - torsoRadius),
		math.Abs(p[2]-torsoCenterLoc[2]) - (torsoHalfLocal[2] - torsoRadius),
	}
	out := 0.0
	for _, x := range q {
		if x > 0 {
			out += x * x
		}
	}
	ins := math.Inf(-1)
	for _, x := range q {
		if x > ins {
			ins = x
		}
	}
	if ins > 0 {
		ins = 0
	}
	return math.Sqrt(out) + ins - torsoRadius
}

// sdGradLocal 盒表面单位外法向（中心差分）。
func sdGradLocal(p V3) V3 {
	const h = 1e-5
	var g V3
	for i := 0; i < 3; i++ {
		a, b := p, p
		a[i] += h
		b[i] -= h
		g[i] = (sdLocal(a) - sdLocal(b)) / (2 * h)
	}
	return g.unit()
}

// segClosestLocal 线段上到盒距离最小的点；盒 SDF 沿线段是凸函数，三分法收敛。
func segClosestLocal(p0, p1 V3) (sd, t float64, p V3) {
	lo, hi := 0.0, 1.0
	for i := 0; i < 120; i++ {
		m1 := lo + (hi-lo)/3
		m2 := hi - (hi-lo)/3
		if sdLocal(p0.lerp(p1, m1)) < sdLocal(p0.lerp(p1, m2)) {
			hi = m2
		} else {
			lo = m1
		}
	}
	t = 0.5 * (lo + hi)
	p = p0.lerp(p1, t)
	return sdLocal(p), t, p
}

// jointsLocal 三节局部四元数 → 四个关节点（躯干局部系），off 为肩点平移修正。
func jointsLocal(q1, q2, q3 quat.Q, off V3) (sh, el, wr, hd V3) {
	r1 := quatMat(q1)
	r2 := r1.mul(quatMat(q2))
	r3 := r2.mul(quatMat(q3))
	down := V3{0, 0, -1}
	sh = shoulderLocal.add(off)
	el = sh.add(r1.mulVec(down).scale(linkLen[0]))
	wr = el.add(r2.mulVec(down).scale(linkLen[1]))
	hd = wr.add(r3.mulVec(down).scale(linkLen[2]))
	return
}

type nearest struct {
	d      float64 // 胶囊表面到躯干表面的有符号距离（格）；<0 为穿入
	seg    int     // 0 上臂 1 前臂 2 手
	pLocal V3      // 轴线上最近点（躯干局部系）
	nLocal V3      // 分离方向（躯干局部系单位外法向）
	jLocal [4]V3
}

func nearestDist(q1, q2, q3 quat.Q, off V3) nearest {
	sh, el, wr, hd := jointsLocal(q1, q2, q3, off)
	ends := [3][2]V3{{sh, el}, {el, wr}, {wr, hd}}
	out := nearest{d: math.Inf(1), jLocal: [4]V3{sh, el, wr, hd}}
	for i := range ends {
		sd, _, p := segClosestLocal(ends[i][0], ends[i][1])
		if d := sd - linkRad[i]; d < out.d {
			out.d, out.seg, out.pLocal = d, i, p
			out.nLocal = sdGradLocal(p)
		}
	}
	return out
}

// capsuleDistLocal 局部点到第 seg 节胶囊表面的有符号距离。
func capsuleDistLocal(j [4]V3, seg int, p V3) float64 {
	ends := [3][2]V3{{j[0], j[1]}, {j[1], j[2]}, {j[2], j[3]}}
	a, b := ends[seg][0], ends[seg][1]
	ab := b.sub(a)
	t := 0.0
	if den := ab.dot(ab); den > 0 {
		t = math.Max(0, math.Min(1, p.sub(a).dot(ab)/den))
	}
	return p.sub(a.lerp(b, t)).len() - linkRad[seg]
}

// voxelOverlap 中心同时落在躯干盒与任一节胶囊内的体素数（"实际观感"判据）。
func voxelOverlap(j [4]V3, cell float64) int {
	n := 0
	nx := int(2*torsoHalfLocal[0]/cell) + 1
	ny := int(2*torsoHalfLocal[1]/cell) + 1
	nz := int(2*torsoHalfLocal[2]/cell) + 1
	for ix := 0; ix < nx; ix++ {
		x := torsoCenterLoc[0] - torsoHalfLocal[0] + float64(ix)*cell
		for iy := 0; iy < ny; iy++ {
			y := torsoCenterLoc[1] - torsoHalfLocal[1] + float64(iy)*cell
			for iz := 0; iz < nz; iz++ {
				z := torsoCenterLoc[2] - torsoHalfLocal[2] + float64(iz)*cell
				p := V3{x, y, z}
				if sdLocal(p) > 0 {
					continue
				}
				if capsuleDistLocal(j, 0, p) <= 0 || capsuleDistLocal(j, 1, p) <= 0 || capsuleDistLocal(j, 2, p) <= 0 {
					n++
				}
			}
		}
	}
	return n
}

// ---------------------------------------------------------------------------
// 关键帧表 → 内核 Clip
// ---------------------------------------------------------------------------

// keyAngles 六个关节角（度）：0 躯干扭转 1 上臂内收 2 上臂前屈 3 肘屈 4 腕屈 5 预留。
type keyAngles [6]float64

type clipSpec struct {
	name string
	keys map[float64]keyAngles
}

func quatX(deg float64) quat.Q { r := deg * math.Pi / 360; return quat.Q{W: math.Cos(r), X: math.Sin(r)} }
func quatY(deg float64) quat.Q { r := deg * math.Pi / 360; return quat.Q{W: math.Cos(r), Y: math.Sin(r)} }
func quatZ(deg float64) quat.Q { r := deg * math.Pi / 360; return quat.Q{W: math.Cos(r), Z: math.Sin(r)} }

func qmul(a, b quat.Q) quat.Q {
	return quat.Q{
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
	}
}
func qconj(q quat.Q) quat.Q { return quat.Q{W: q.W, X: -q.X, Y: -q.Y, Z: -q.Z} }

func poseFromAngles(a keyAngles) api.Pose {
	p := api.NewPose(bones)
	p.Rot[0] = quatZ(a[0])
	p.Rot[1] = qmul(quatY(a[1]), quatX(a[2]))
	p.Rot[2] = quatX(a[3])
	p.Rot[3] = quatX(a[4])
	return p
}

func (c clipSpec) clip() api.Clip {
	n := int(math.Round(duration / keyDt))
	keys := make([]api.Key, 0, n+1)
	for k := 0; k <= n; k++ {
		t := float64(k) * keyDt
		keys = append(keys, api.Key{Time: t, Pose: poseFromAngles(c.keys[t])})
	}
	return api.Clip{Keys: keys, Loop: false}
}

// clearance 该位姿下臂与躯干的最近距离（格）；把躯干旋转反作用到臂上，
// 等价于在躯干局部系里比较。
func clearance(p api.Pose, off V3) nearest {
	q1 := qmul(qconj(p.Rot[0]), p.Rot[1])
	return nearestDist(q1, p.Rot[2], p.Rot[3], off)
}

// ---------------------------------------------------------------------------
// 三组动作（事故记录件）：[躯干扭转, 上臂内收, 上臂前屈, 肘屈, 腕屈, 预留]，度。
// ---------------------------------------------------------------------------

func clipA() clipSpec {
	return clipSpec{name: "A 抬手过胸（内收峰值早）", keys: map[float64]keyAngles{
		13.0: {4, 0, 0, 0, 0, 0},
		13.5: {6, 12, 2, 0, 0, 0},
		14.0: {6, 18, 3, 62, 0, 0},
		14.5: {4, 9, 2, 78, 0, 0},
		15.0: {0, 0, 0, 0, 0, 0},
	}}
}

func clipB() clipSpec {
	return clipSpec{name: "B 侧摆内收（内收峰值晚、肘屈浅）", keys: map[float64]keyAngles{
		13.5: {0, 0, 0, 0, 0, 0},
		14.0: {2, 9, 4, 0, 0, 0},
		14.5: {4, 13, 6, 24, 0, 0},
		15.0: {3, 8, 5, 32, 0, 0},
		15.5: {0, 0, 0, 0, 0, 0},
	}}
}

func clipC() clipSpec {
	return clipSpec{name: "C 深内收（内收峰值最深）", keys: map[float64]keyAngles{
		12.5: {0, 0, 0, 0, 0, 0},
		13.0: {3, 8, 1, 0, 0, 0},
		13.5: {5, 15, 2, 8, 0, 0},
		14.0: {5, 17, 2, 40, 0, 0},
		14.5: {3, 8, 1, 52, 0, 0},
		15.0: {0, 0, 0, 0, 0, 0},
	}}
}

// ---------------------------------------------------------------------------
// 分析
// ---------------------------------------------------------------------------

type frameRow struct {
	Frame  int
	Time   float64
	Dist   float64
	Seg    int
	Vel    float64 // 中心差分，格/s
	Back   float64 // 单侧差分 d[k]-d[k-1]，格/s
	Fwd    float64 // 单侧差分 d[k+1]-d[k]，格/s
	Voxels int
}

type clipResult struct {
	Spec clipSpec
	Clip api.Clip
	Rows []frameRow

	Onset, End       int
	Extremum         int
	MinDist          float64
	CrossOK          bool // 极小帧单侧差分是否由负变正
	SubT, SubDist    float64
	SubLeft, SubRight float64 // 连续极小时刻的左/右导数，格/s

	// 修正
	RotCeil     float64 // 纯旋转（肩外展）能达到的最大间隙，格
	RotCeilDeg  float64 // 达到上限所需外展角，度
	TransNeed   float64 // 极值帧沿分离法向平移到容差所需的量，格
	TransMax    float64 // 整个穿模窗口内逐帧平移需求的最大值，格
	TransNormal V3      // 极值帧分离方向（躯干局部系）
	Corrected   float64 // 平移修正后极值帧的最近距离，格

	// 关键帧对照
	KeyOnset, KeyEnd int
	KeyMinDist       float64
	KeyMinT          float64

	// 观感对照
	VisOnset, VisEnd int
	VisAtGeo, VisAtEnd int
}

func sampleAt(c api.Clip, t float64) api.Pose {
	p, err := api.Sample(c, t, opt)
	if err != nil {
		panic(err)
	}
	return p
}

func analyse(spec clipSpec) *clipResult {
	cl := spec.clip()
	n := int(math.Round(duration * fps))
	res := &clipResult{Spec: spec, Clip: cl, Onset: -1, End: -1, KeyOnset: -1, KeyEnd: -1, VisOnset: -1, VisEnd: -1}

	dists := make([]float64, n+1)
	nds := make([]nearest, n+1)
	vox := make([]int, n+1)
	for k := 0; k <= n; k++ {
		nd := clearance(sampleAt(cl, float64(k)/fps), V3{})
		dists[k], nds[k] = nd.d, nd
		vox[k] = voxelOverlap(nd.jLocal, 0.25)
	}
	for k := 0; k <= n; k++ {
		row := frameRow{Frame: k, Time: float64(k) / fps, Dist: dists[k], Seg: nds[k].seg, Voxels: vox[k]}
		switch {
		case k == 0:
			row.Vel = (dists[1] - dists[0]) * fps
			row.Fwd = row.Vel
		case k == n:
			row.Vel = (dists[k] - dists[k-1]) * fps
			row.Back = row.Vel
		default:
			row.Vel = (dists[k+1] - dists[k-1]) * (fps / 2)
			row.Back = (dists[k] - dists[k-1]) * fps
			row.Fwd = (dists[k+1] - dists[k]) * fps
		}
		res.Rows = append(res.Rows, row)
	}
	minK := 0
	for k := 1; k <= n; k++ {
		if dists[k] < dists[minK] {
			minK = k
		}
		if dists[k] < 0 {
			if res.Onset < 0 {
				res.Onset = k
			}
			res.End = k
		}
	}
	if res.Onset < 0 {
		panic(spec.name + "：没有穿模")
	}
	res.Extremum, res.MinDist = minK, dists[minK]
	res.CrossOK = res.Rows[minK].Back < 0 && res.Rows[minK].Fwd > 0

	// 连续细化：极小帧 ±1 帧内三分搜索，再取左右数值导数验证 d'₋ ≤ 0 ≤ d'₊。
	dAt := func(t float64) float64 { return clearance(sampleAt(cl, t), V3{}).d }
	lo, hi := float64(minK-1)/fps, float64(minK+1)/fps
	for i := 0; i < 120; i++ {
		m1, m2 := lo+(hi-lo)/3, hi-(hi-lo)/3
		if dAt(m1) < dAt(m2) {
			hi = m2
		} else {
			lo = m1
		}
	}
	res.SubT = 0.5 * (lo + hi)
	res.SubDist = dAt(res.SubT)
	const h = 1e-4
	res.SubLeft = (dAt(res.SubT) - dAt(res.SubT-h)) / h
	res.SubRight = (dAt(res.SubT+h) - dAt(res.SubT)) / h

	// 修正一：纯旋转（肩外展，躯干局部 -y 轴）能达到的间隙上限。
	// 扫描 0..180°；肩点球囊决定了上限，单调上升到顶后持平。
	pose := sampleAt(cl, float64(minK)/fps)
	rotCorr := func(deg float64) float64 {
		q1 := qmul(quatY(-deg), qmul(qconj(pose.Rot[0]), pose.Rot[1]))
		return nearestDist(q1, pose.Rot[2], pose.Rot[3], V3{}).d
	}
	res.RotCeil, res.RotCeilDeg = math.Inf(-1), 0
	for deg := 0.0; deg <= 180.0; deg += 0.05 {
		if d := rotCorr(deg); d > res.RotCeil {
			res.RotCeil, res.RotCeilDeg = d, deg
		}
	}

	// 修正二：沿分离法向平移臂（肩点 offset），二分求回到容差的最小量。
	transCorr := func(nd nearest, delta float64) float64 {
		q1 := qmul(qconj(pose.Rot[0]), pose.Rot[1])
		return nearestDist(q1, pose.Rot[2], pose.Rot[3], nd.nLocal.scale(delta)).d
	}
	bisect := func(nd nearest, f func(float64) float64) float64 {
		lo, hi := 0.0, 8.0
		for i := 0; i < 80; i++ {
			mid := 0.5 * (lo + hi)
			if f(mid) >= tol {
				hi = mid
			} else {
				lo = mid
			}
		}
		return hi
	}
	ndMin := nds[minK]
	res.TransNormal = ndMin.nLocal
	res.TransNeed = bisect(ndMin, func(d float64) float64 { return transCorr(ndMin, d) })
	res.Corrected = transCorr(ndMin, res.TransNeed)
	// 整个窗口逐帧平移需求的最大值（常值修正要覆盖最深处）。
	for k := res.Onset; k <= res.End; k++ {
		pk := sampleAt(cl, float64(k)/fps)
		ndk := clearance(pk, V3{})
		need := bisect(ndk, func(d float64) float64 {
			q1 := qmul(qconj(pk.Rot[0]), pk.Rot[1])
			return nearestDist(q1, pk.Rot[2], pk.Rot[3], ndk.nLocal.scale(d)).d
		})
		if need > res.TransMax {
			res.TransMax = need
		}
	}

	// 关键帧对照：只在 0.5 s 关键帧上算。
	res.KeyMinDist = math.Inf(1)
	for k := 0; k <= int(math.Round(duration/keyDt)); k++ {
		t := float64(k) * keyDt
		d := clearance(sampleAt(cl, t), V3{}).d
		if d < res.KeyMinDist {
			res.KeyMinDist, res.KeyMinT = d, t
		}
		if d < 0 {
			f := int(math.Round(t * fps))
			if res.KeyOnset < 0 || f < res.KeyOnset {
				res.KeyOnset = f
			}
			if f > res.KeyEnd {
				res.KeyEnd = f
			}
		}
	}

	// 观感对照：重叠体素数达到阈值才算"看得见"。
	for k := 0; k <= n; k++ {
		if vox[k] >= visThresh {
			if res.VisOnset < 0 {
				res.VisOnset = k
			}
			res.VisEnd = k
		}
	}
	res.VisAtGeo, res.VisAtEnd = vox[res.Onset], vox[res.End]
	return res
}

// ---------------------------------------------------------------------------
// 输出
// ---------------------------------------------------------------------------

func fmtF(x float64) string { return strconv.FormatFloat(x, 'f', 4, 64) }

func flipText(r *clipResult, k int) string {
	if k <= 0 || k >= len(r.Rows)-1 {
		return ""
	}
	a := r.Rows[k].Dist - r.Rows[k-1].Dist
	b := r.Rows[k+1].Dist - r.Rows[k].Dist
	if a < 0 && b > 0 {
		return "负→正"
	}
	if a > 0 && b < 0 {
		return "正→负"
	}
	return ""
}

func (r *clipResult) table(w *strings.Builder, from, to int) {
	w.WriteString("| 帧 | t(s) | 最近距离(格) | 最近节段 | 距离速度(格/s) | 过零 | 体素 |\n")
	w.WriteString("|---:|---:|---:|---:|---:|:--:|---:|\n")
	for k := from; k <= to; k++ {
		row := r.Rows[k]
		seg := [3]string{"上臂", "前臂", "手"}[row.Seg]
		w.WriteString(fmt.Sprintf("| %d | %.3f | %s | %s | %s | %s | %d |\n",
			row.Frame, row.Time, fmtF(row.Dist), seg, fmtF(row.Vel), flipText(r, k), row.Voxels))
	}
}

func render(results []*clipResult) string {
	var b strings.Builder
	b.WriteString("# 右臂穿躯干复盘（逐帧最近距离）\n\n")
	b.WriteString("距离单位为格，穿入判据为最近距离 < 0，容差 0.5 格。30 fps，关键帧 0.5 s 一张，\n")
	b.WriteString("最近距离逐帧用内核 `api.Sample` 取样后做正向运动学求得，关键帧之间的帧全部计算，不只取关键帧。\n\n")

	b.WriteString(`## 定位原理：极小值必在相对速度过零处（证明）

设 d(t) 为臂与躯干的最近距离，P(t)、Q(t) 为最近点对，n̂(t) 为躯干表面在 Q 处的单位外法向。
在最近点对唯一、不跨越几何特征的区间上 d 可微，且带符号距离的标准结论给出

  d′(t) = n̂(t)·(v_arm(P) − v_torso(Q))

即距离变化率等于**相对速度沿分离法向的分量**——切向分量只引起滑动，不改变一阶距离。
若 t* 是内部极小点且 d 在 t* 可微，则 d′(t*)=0，即相对速度的法向分量在 t* 为零；
t* 之前 d′<0（两者接近），之后 d′>0（两者分离），接近速度由负变正——过零。
所以"找相对速度过零的帧"就是"找极小值"的充分定位条件。

两点把命题说准确：

1. 过零的是相对速度的**法向分量**（接近速度），不是相对速度矢量本身；
   纯切向滑动时相对速度不为零但距离不变。
2. 若极小点恰在特征切换处（最近点从一节跳到另一节），d 不可微，
   但左导数 ≤ 0、右导数 ≥ 0，接近速度仍由负跳正，离散意义下仍是过零。

逐帧离散版：连续极小时刻 t* 一般落在两帧之间。帧序列的极小帧 k* 满足单侧差分变号
（d[k*]−d[k*−1] < 0 且 d[k*+1]−d[k*] > 0），k* 与"离 t* 最近的帧"最多差一帧——
这正是起止帧可能与实际观感错一帧的来源，必须逐组核对。

`)

	for _, r := range results {
		b.WriteString(fmt.Sprintf("## %s\n\n", r.Spec.name))
		b.WriteString(fmt.Sprintf("穿模区间：第 **%d** 帧（%.3f s）至第 **%d** 帧（%.3f s）；最近距离极小在第 **%d** 帧（%.3f s），值 **%s** 格（穿深 %s 格，距容差缺口 %s 格）。\n\n",
			r.Onset, r.Rows[r.Onset].Time, r.End, r.Rows[r.End].Time,
			r.Extremum, r.Rows[r.Extremum].Time, fmtF(r.MinDist), fmtF(-r.MinDist), fmtF(tol-r.MinDist)))
		row := r.Rows[r.Extremum]
		b.WriteString(fmt.Sprintf("过零验证：极小帧单侧差分 %s → %s 格/s（由负变正：%v）；连续细化极小时刻 %.6f s，距离 %s 格，左导数 %s、右导数 %s 格/s。\n\n",
			fmtF(row.Back), fmtF(row.Fwd), r.CrossOK, r.SubT, fmtF(r.SubDist), fmtF(r.SubLeft), fmtF(r.SubRight)))
		b.WriteString(fmt.Sprintf("修正量：**纯旋转不可行**——肩外展扫描 0–180° 的间隙上限只有 %s 格（在 %s° 处达到），低于 0.5 格容差；原因是肩点本身距躯干表面 0.2 格（肩锚点 x=5.2，上臂胶囊半径 1.0），任何绕肩旋转都动不了它。可行修正为沿分离法向 (%.3f, %.3f, %.3f) 平移手臂（肩轨道 offset）：极值帧需 **%s 格**，修正后最近距离 %s 格（≥0.5）；整个穿模窗口逐帧需求的最大值 %s 格，常值修正取它即可全窗口达标。等价地，把肩锚点沿法向外移 ≥ %s 格（使静止间隙达到容差）后，旋转修正才重新可用。\n\n",
			fmtF(r.RotCeil), fmtF(r.RotCeilDeg),
			r.TransNormal[0], r.TransNormal[1], r.TransNormal[2],
			fmtF(r.TransNeed), fmtF(r.Corrected), fmtF(r.TransMax), fmtF(tol-0.2)))
		b.WriteString(fmt.Sprintf("关键帧采样对照：只在关键帧上算，极小 %s 格（%.4f s），起止帧 %d–%d；逐帧极小 %s 格，**最近距离偏差 %s 格**。\n\n",
			fmtF(r.KeyMinDist), r.KeyMinT, r.KeyOnset, r.KeyEnd, fmtF(r.MinDist), fmtF(r.KeyMinDist-r.MinDist)))
		b.WriteString(fmt.Sprintf("观感（0.25 格体素，阈值 %d 个）对照：可见起止帧 %d–%d，与几何起止差 **%+d / %+d 帧**；几何起点帧体素 %d，终点帧 %d。\n\n",
			visThresh, r.VisOnset, r.VisEnd, r.VisOnset-r.Onset, r.VisEnd-r.End, r.VisAtGeo, r.VisAtEnd))
		from := r.Onset - 3
		if from < 0 {
			from = 0
		}
		to := r.End + 3
		if to > len(r.Rows)-1 {
			to = len(r.Rows) - 1
		}
		r.table(&b, from, to)
		b.WriteString("\n")
	}

	b.WriteString("## 三组汇总\n\n")
	b.WriteString("| 组 | 穿模起止帧 | 极小帧 | 极小值(格) | 过零 | 平移修正(格) | 关键帧法偏差(格) | 观感差(起/止) |\n")
	b.WriteString("|---|---|---|---|---|---|---|---|\n")
	for _, r := range results {
		b.WriteString(fmt.Sprintf("| %s | %d–%d | %d | %s | %v | %s | %s | %+d/%+d |\n",
			r.Spec.name, r.Onset, r.End, r.Extremum, fmtF(r.MinDist), r.CrossOK,
			fmtF(r.TransNeed), fmtF(r.KeyMinDist-r.MinDist), r.VisOnset-r.Onset, r.VisEnd-r.End))
	}
	return b.String()
}

func writeCSV(path string, results []*clipResult) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	defer w.Flush()
	if err := w.Write([]string{"clip", "frame", "t_s", "dist_cell", "seg", "vel_cell_s", "voxels"}); err != nil {
		return err
	}
	for _, r := range results {
		for _, row := range r.Rows {
			seg := [3]string{"upper", "fore", "hand"}[row.Seg]
			if err := w.Write([]string{r.Spec.name, strconv.Itoa(row.Frame), fmtF(row.Time), fmtF(row.Dist), seg, fmtF(row.Vel), strconv.Itoa(row.Voxels)}); err != nil {
				return err
			}
		}
	}
	return nil
}

type jsonResult struct {
	Name           string  `json:"name"`
	Onset          int     `json:"onsetFrame"`
	End            int     `json:"endFrame"`
	Extremum       int     `json:"extremumFrame"`
	MinDist        float64 `json:"minDistCell"`
	CrossOK        bool    `json:"velocityZeroCrossing"`
	RotCeil        float64 `json:"rotationOnlyCeilingCell"`
	TransNeed      float64 `json:"correctionTranslateCell"`
	TransMax       float64 `json:"correctionTranslateWindowMaxCell"`
	KeyMinDist     float64 `json:"keyMinDistCell"`
	KeyOnset       int     `json:"keyOnsetFrame"`
	KeyEnd         int     `json:"keyEndFrame"`
	VisOnset       int     `json:"visualOnsetFrame"`
	VisEnd         int     `json:"visualEndFrame"`
	VisOnsetDelta  int     `json:"visualOnsetDeltaFrames"`
	VisEndDelta    int     `json:"visualEndDeltaFrames"`
}

func writeSummary(path string, results []*clipResult) error {
	out := make([]jsonResult, 0, len(results))
	for _, r := range results {
		out = append(out, jsonResult{
			Name: r.Spec.name, Onset: r.Onset, End: r.End, Extremum: r.Extremum, MinDist: r.MinDist,
			CrossOK: r.CrossOK, RotCeil: r.RotCeil, TransNeed: r.TransNeed, TransMax: r.TransMax,
			KeyMinDist: r.KeyMinDist, KeyOnset: r.KeyOnset, KeyEnd: r.KeyEnd,
			VisOnset: r.VisOnset, VisEnd: r.VisEnd,
			VisOnsetDelta: r.VisOnset - r.Onset, VisEndDelta: r.VisEnd - r.End,
		})
	}
	b, err := json.MarshalIndent(out, "", "  ")
	if err != nil {
		return err
	}
	return os.WriteFile(path, append(b, '\n'), 0o644)
}

func main() {
	results := make([]*clipResult, 0, 3)
	for _, s := range []clipSpec{clipA(), clipB(), clipC()} {
		results = append(results, analyse(s))
	}
	outDir := filepath.Join("artifacts", "penetration")
	if err := os.MkdirAll(outDir, 0o755); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if err := writeCSV(filepath.Join(outDir, "frames.csv"), results); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if err := writeSummary(filepath.Join(outDir, "summary.json"), results); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	report := render(results)
	if err := os.WriteFile(filepath.Join(outDir, "report.md"), []byte(report), 0o644); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	fmt.Print(report)
}
