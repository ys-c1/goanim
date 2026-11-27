package main

import (
	"fmt"
	"math"

	"goanim/api"
	"goanim/internal/quat"
)

// sequence 是三组关键帧序列之一。
type sequence struct {
	name string
	keys []quat.Q
	pose []float64 // 每帧绕轴的整角（度），仅用于展示
	desc string
}

func xKey(deg float64) quat.Q {
	return quat.FromAxisAngle([3]float64{1, 0, 0}, deg*math.Pi/180)
}

func zKey(deg float64) quat.Q {
	return quat.FromAxisAngle([3]float64{0, 0, 1}, deg*math.Pi/180)
}

func sequences() []sequence {
	return []sequence{
		{
			name: "A 跨过 180° 的小步扫掠",
			desc: "绕 x 轴",
			keys: []quat.Q{xKey(179), xKey(179.5), xKey(180), xKey(180.5), xKey(181)},
			pose: []float64{179, 179.5, 180, 180.5, 181},
		},
		{
			name: "B 跨过 180° 的往返",
			desc: "绕 x 轴",
			keys: []quat.Q{xKey(175), xKey(180), xKey(185), xKey(180), xKey(175)},
			pose: []float64{175, 180, 185, 180, 175},
		},
		{
			name: "C 整圈",
			desc: "绕 z 轴",
			keys: []quat.Q{zKey(0), zKey(45), zKey(90), zKey(135), zKey(180), zKey(225), zKey(270), zKey(315), zKey(360)},
			pose: []float64{0, 45, 90, 135, 180, 225, 270, 315, 360},
		},
	}
}

func runSigns() {
	for _, s := range sequences() {
		g := api.SignGreedy(s.keys)
		o := api.SignOptimal(s.keys)
		fmt.Printf("== %s（%s，%d 帧）==\n", s.name, s.desc, len(s.keys))
		fmt.Printf("姿态角(°):   ")
		for _, p := range s.pose {
			fmt.Printf("%8.1f", p)
		}
		fmt.Println()
		for _, row := range []struct {
			label string
			c     api.SignChoice
		}{{"贪心", g}, {"递推", o}} {
			steps := row.c.StepsDeg()
			cum := row.c.CumulativeDeg()
			fmt.Printf("%s 符号:  %s\n", row.label, row.c.BitsString())
			fmt.Printf("%s 段转角:", row.label)
			for _, v := range steps {
				fmt.Printf("%8.2f", v)
			}
			fmt.Println()
			fmt.Printf("%s 绕行角:", row.label)
			for _, v := range cum {
				fmt.Printf("%8.2f", v)
			}
			fmt.Printf("   合计 %.3f°\n", row.c.TotalDeg())
		}
		improve := g.TotalDeg() - o.TotalDeg()
		fmt.Printf("递推相对贪心减少: %.3f°\n", improve)
		fix := api.SignPropagate(s.keys)
		fmt.Printf("沿链传播解: 符号 %s  合计 %.3f°  （与递推同解）\n\n", fix.BitsString(), fix.TotalDeg())
	}
}
