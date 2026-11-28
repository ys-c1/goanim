// Package drift 给出一条可复现的位姿压缩管线，并量化连续多次压缩解压后的姿态漂移。
//
// 压缩管线（便于复算）：
//   - 位姿按四元数逐分量定点量化，每分量 b bit，网格步长 Δ = 2/(2^b-1)，覆盖 [-1,1]；
//   - 解压后四元数重新归一化，保证输出仍是单位四元数；
//   - 同一段关键帧连续压缩 n 次：第 i 次的输入就是第 i-1 次的输出，中间不做别的处理。
//
// 三种舍入规则都是真实的量化器，不是人为注入的噪声：
//
//	Dither   零均值、独立      → 预期 RMS ∝ √n
//	Truncate 非零均值、方向相关 → 预期 RMS ∝ n
//	Nearest  零均值、幂等       → 预期饱和（既非 √n 也非 n）
package drift

import (
	"math"

	"goanim/internal/quat"
)

// Mode 是舍入规则。
type Mode int

const (
	// Nearest 取最近网格点。误差近对称零均值；映射幂等，已在网格上的分量
	// 再压一次仍落在同一格点，连续压缩同一份数据时漂移饱和。
	Nearest Mode = iota
	// Dither 每次压缩给每个分量加独立零均值抖动再取最近点。破坏不动点，
	// 使各次舍入误差独立、无偏置。
	Dither
	// Truncate 向 -∞ 取整。误差恒在 [0,Δ)，均值 -Δ/2，且相邻两次方向一致。
	// 这是“连续压缩同一份数据”时最常见的真实退化形态。
	Truncate
)

var modeNames = [...]string{"nearest", "dither", "truncate"}

func (m Mode) String() string {
	if int(m) >= 0 && int(m) < len(modeNames) {
		return modeNames[m]
	}
	return "unknown"
}

// Step 是量化网格步长；bits 位覆盖 [-1,1]。
func Step(bits int) float64 { return 2.0 / float64((int64(1)<<uint(bits))-1) }

// Quantizer 持有量化参数与确定性抖动源。
type Quantizer struct {
	Bits int
	Mode Mode
	rng  *splitMix
}

// NewQuantizer 构造量化器。同一 seed 逐位复现。
func NewQuantizer(bits int, mode Mode, seed uint64) *Quantizer {
	q := &Quantizer{Bits: bits, Mode: mode}
	if mode == Dither {
		q.rng = newSplitMix(seed)
	}
	return q
}

// Quant 压缩再解压一个四元数：逐分量量化后归一化。
func (qz *Quantizer) Quant(q quat.Q) quat.Q {
	d := Step(qz.Bits)
	in := [4]float64{q.W, q.X, q.Y, q.Z}
	off := [4]float64{}
	switch qz.Mode {
	case Dither:
		for i := range off {
			off[i] = (qz.rng.Float64() - 0.5) * d
		}
	}
	var o [4]float64
	for i := range in {
		o[i] = quantOne(in[i], d, off[i], qz.Mode)
	}
	return quat.Q{W: o[0], X: o[1], Y: o[2], Z: o[3]}.Normalize()
}

func quantOne(c, d, off float64, mode Mode) float64 {
	// 编码：信号加偏置，量化，解码时减掉偏置。
	x := (c + off + 1) / d
	var code float64
	if mode == Truncate {
		code = floor(x)
	} else {
		code = floor(x + 0.5) // 其余模式都取最近网格点
	}
	return -1 + code*d - off
}

func floor(x float64) float64 {
	i := float64(int64(x))
	if x < 0 && i != x {
		i--
	}
	return i
}

// splitMix64 是确定性伪随机源：不依赖全局状态，同 seed 逐位复现。
type splitMix struct{ state uint64 }

func newSplitMix(seed uint64) *splitMix { return &splitMix{state: seed} }

func (s *splitMix) next() uint64 {
	s.state += 0x9e3779b97f4a7c15
	z := s.state
	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9
	z = (z ^ (z >> 27)) * 0x94d049bb133111eb
	return z ^ (z >> 31)
}

// Float64 返回 [0,1) 均匀分布。
func (s *splitMix) Float64() float64 {
	return float64(s.next()>>11) / float64(1<<53)
}

// Norm 返回标准正态样本（Box-Muller）。
func (s *splitMix) Norm() float64 {
	u1 := s.Float64()
	if u1 < 1e-300 {
		u1 = 1e-300
	}
	u2 := s.Float64()
	return math.Sqrt(-2*math.Log(u1)) * math.Cos(2*math.Pi*u2)
}
