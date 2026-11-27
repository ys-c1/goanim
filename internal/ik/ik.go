// Package ik 提供两骨解析 IK。
package ik

import (
	"fmt"
	"math"

	"goanim/internal/model"
)

// TwoBone 返回肘关节内角（弧度），不可达时报错。
func TwoBone(upper, lower, target float64) (float64, error) {
	if upper <= 0 || lower <= 0 || target <= 0 {
		return 0, fmt.Errorf("%w: upper=%v lower=%v target=%v", model.ErrBadOption, upper, lower, target)
	}
	if target > upper+lower || target < math.Abs(upper-lower) {
		return 0, fmt.Errorf("%w: target=%v 不可达", model.ErrBadOption, target)
	}
	c := (upper*upper + lower*lower - target*target) / (2 * upper * lower)
	if c > 1 {
		c = 1
	}
	if c < -1 {
		c = -1
	}
	return math.Acos(c), nil
}
