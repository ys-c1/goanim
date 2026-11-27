// Package model 定义位姿与关键帧，供各层共用，避免循环依赖。
package model

import (
	"errors"

	"goanim/internal/quat"
)

var (
	ErrBadOption = errors.New("参数非法")
	ErrBadBone   = errors.New("骨骼编号越界")
	ErrBadWeight = errors.New("权重未归一")
)

// Pose 是每根骨骼的局部旋转与平移。
type Pose struct {
	Rot []quat.Q
	Pos [][3]float64
}

// NewPose 建一个零位姿，旋转初始化为单位四元数。
func NewPose(n int) Pose {
	p := Pose{Rot: make([]quat.Q, n), Pos: make([][3]float64, n)}
	for i := range p.Rot {
		p.Rot[i] = quat.Identity()
	}
	return p
}

// Key 是一个关键帧。
type Key struct {
	Time float64
	Pose Pose
}

// Clip 是一段关键帧序列。
type Clip struct {
	Keys []Key
	Loop bool
}
