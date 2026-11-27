// 独立核对：用 Go 的 float32/float64 复跑逐项与成对树形累加，
// 与 analysis/accum_order.py 的结果逐位对照（IEEE-754 保证应完全一致）。
// 运行：go run ./analysis/accum_check.go
package main

import (
	"fmt"
	"math"
)

var w4 = []float64{
	0.27266160462240446,
	0.32512021428987330,
	0.26305906240822313,
	0.13915911867949898,
}

var w16 = []float64{
	0.07835893801550700,
	0.04771672459237632,
	0.07052876891153485,
	0.025176221850445206,
	0.05097911916320965,
	0.07942276467944599,
	0.08610275752850208,
	0.04124905378717592,
	0.022349909574201132,
	0.07066652036939604,
	0.04889098819051109,
	0.05339030420214479,
	0.05999540159177186,
	0.09618572622285432,
	0.09288375597335588,
	0.07610304534756777,
}

func seq64(w []float64) float64 {
	s := w[0]
	for _, x := range w[1:] {
		s += x // 左结合，顺序即下标升序
	}
	return s
}

func tree64(w []float64) float64 {
	lvl := append([]float64(nil), w...)
	for len(lvl) > 1 {
		nxt := make([]float64, 0, (len(lvl)+1)/2)
		for i := 0; i < len(lvl); i += 2 {
			if i+1 < len(lvl) {
				nxt = append(nxt, lvl[i]+lvl[i+1]) // 相邻两两合并
			} else {
				nxt = append(nxt, lvl[i]) // 奇数尾项上提
			}
		}
		lvl = nxt
	}
	return lvl[0]
}

func to32(w []float64) []float32 {
	a := make([]float32, len(w))
	for i, x := range w {
		a[i] = float32(x)
	}
	return a
}

func seq32(w []float32) float32 {
	s := w[0]
	for _, x := range w[1:] {
		s += x
	}
	return s
}

func tree32(w []float32) float32 {
	lvl := append([]float32(nil), w...)
	for len(lvl) > 1 {
		nxt := make([]float32, 0, (len(lvl)+1)/2)
		for i := 0; i < len(lvl); i += 2 {
			if i+1 < len(lvl) {
				nxt = append(nxt, lvl[i]+lvl[i+1])
			} else {
				nxt = append(nxt, lvl[i])
			}
		}
		lvl = nxt
	}
	return lvl[0]
}

func report(name string, w []float64) {
	fmt.Printf("==== %s n=%d ====\n", name, len(w))
	// float64
	s64, t64 := seq64(w), tree64(w)
	es64, et64 := math.Abs(s64-1), math.Abs(t64-1)
	fmt.Printf("[float64] e_seq=%.4e e_tree=%.4e ratio=%.4f tree<seq=%v\n",
		es64, et64, es64/et64, et64 < es64)
	// float32
	w32 := to32(w)
	s32, t32 := seq32(w32), tree32(w32)
	es32, et32 := math.Abs(float64(s32)-1), math.Abs(float64(t32)-1)
	fmt.Printf("[float32] e_seq=%.4e e_tree=%.4e ratio=%.4f tree<seq=%v\n",
		es32, et32, es32/et32, et32 < es32)
}

func main() {
	report("A", w4)
	report("B", w16)
}
