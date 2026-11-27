# goanim

骨骼动画内核，支持关键帧采样、位姿混合与两骨 IK。

- `api/` 对外入口，`Options` 是参数声明处
- `internal/model/` 位姿与关键帧定义，各层共用
- `internal/quat/` 单位四元数，球面插值自动选短弧
- `internal/clip/` 关键帧采样，支持 step / linear / cubic
- `internal/blend/` 位姿加权混合，权重不归一会报错
- `internal/ik/` 两骨解析 IK，超出可达范围报错
- `internal/simplify/` 关键帧变差压缩：最大姿态夹角、总变差、控制点数记账下界与贪心 2-近似
- `cmd/goanim/` 命令行，`sample` 子命令导出某时刻的骨骼四元数
- `cmd/simplify/` 命令行，对非均匀转角合成 clip 比较控制点数与下界，见 `docs/simplify.md`

```
make test
go run ./cmd/goanim sample --t 0.5 --bones 4
go run ./cmd/simplify
```
