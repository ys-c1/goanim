package main

import (
	"fmt"
	"os"

	"goanim/api"
	"goanim/internal/quat"
)

func runSample(args []string) {
	fs := newFlagSet("sample")
	t := fs.Float64("t", 0.5, "采样时刻")
	bones := fs.Int("bones", 4, "骨骼数")
	if err := fs.Parse(args); err != nil {
		os.Exit(2)
	}
	opt := api.Options{Bones: *bones, Interp: "linear", Epsilon: 1e-6}
	c := api.Clip{Loop: true, Keys: []api.Key{
		{Time: 0, Pose: api.NewPose(*bones)},
		{Time: 1, Pose: rotPose(*bones, quat.Q{W: 1, X: 0.2, Y: 0.1, Z: 0.05})},
	}}
	p, err := api.Sample(c, *t, opt)
	if err != nil {
		fmt.Fprintln(os.Stderr, "sample failed:", err)
		os.Exit(1)
	}
	for i := range p.Rot {
		q := p.Rot[i]
		fmt.Printf("bone=%d w=%.6f x=%.6f y=%.6f z=%.6f\n", i, q.W, q.X, q.Y, q.Z)
	}
}

func rotPose(n int, q quat.Q) api.Pose {
	p := api.NewPose(n)
	for i := range p.Rot {
		p.Rot[i] = q.Normalize()
	}
	return p
}
