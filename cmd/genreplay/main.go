// 生成右肘抬手动作的回放日志（JSONL）。
// 关键帧经 goanim 内核（clip.Eval + quat.Slerp，短弧选支）采样；
// 第 44 帧处的关键帧按四元数双重覆盖取负写入，模拟采集/导出链的选支翻转。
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
	fps        = 30.0
	nFrames    = 60
	rightElbow = 3
	nBones     = 4
	// 抬手段：绕固定局部轴匀速屈肘，物理角速度 2.5 rad/s。
	baseFrame = 32
	speed     = 2.5 // rad/s
	keyStride = 4   // 每 4 帧一个关键帧
	outPath   = "/home/ys/tmp/goanim-elbow/replaylog/replay.jsonl"
)

var axis = [3]float64{0.3, 0.9, 0.25}

func rotQ(angle float64) quat.Q {
	h := angle / 2
	s := math.Sin(h)
	n := math.Sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2])
	return quat.Q{W: math.Cos(h), X: axis[0] / n * s, Y: axis[1] / n * s, Z: axis[2] / n * s}
}

type frameRecord struct {
	TS    float64 `json:"ts"`
	Frame int     `json:"frame"`
	Bone  int     `json:"bone"`
	W     float64 `json:"w"`
	X     float64 `json:"x"`
	Y     float64 `json:"y"`
	Z     float64 `json:"z"`
}

func main() {
	// 关键帧：32,36,40,44,48；44 帧关键帧整体取负（同一物理旋转的对跖表示）。
	var keys []api.Key
	for k := 0; k <= 5; k++ {
		kf := baseFrame + k*keyStride
		angle := speed * float64(kf-baseFrame) / fps
		q := rotQ(angle)
		if kf == 44 {
			q = q.Neg()
		}
		pose := api.NewPose(nBones)
		pose.Rot[rightElbow] = q
		keys = append(keys, api.Key{Time: float64(kf) / fps, Pose: pose})
	}
	clip := api.Clip{Loop: false, Keys: keys}
	opt := api.Options{Bones: nBones, Interp: "linear", Epsilon: 1e-6}

	if err := os.MkdirAll(filepath.Dir(outPath), 0o755); err != nil {
		panic(err)
	}
	out, err := os.Create(outPath)
	if err != nil {
		panic(err)
	}
	defer out.Close()
	enc := json.NewEncoder(out)

	for f := 0; f < nFrames; f++ {
		t := float64(f) / fps
		pose, err := api.Sample(clip, t, opt)
		if err != nil {
			panic(err)
		}
		q := pose.Rot[rightElbow]
		rec := frameRecord{TS: t, Frame: f, Bone: rightElbow, W: q.W, X: q.X, Y: q.Y, Z: q.Z}
		if err := enc.Encode(rec); err != nil {
			panic(err)
		}
	}
	fmt.Printf("wrote %d frames, bone=%d (right elbow), t0=0 dt=%.4fs -> %s\n",
		nFrames, rightElbow, 1/fps, outPath)
}
