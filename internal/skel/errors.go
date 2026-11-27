package skel

import "errors"

// 层级定义错误。
var (
	ErrBadParent = errors.New("父骨骼编号越界")
	ErrTwoRoots  = errors.New("存在多个根骨骼")
	ErrNoRoot    = errors.New("缺少根骨骼")
	ErrBadOrder  = errors.New("父骨骼必须先于子骨骼出现，层级含环或顺序非法")
)
