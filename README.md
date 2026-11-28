# goanim

骨骼动画内核，支持关键帧采样、位姿混合与两骨 IK。

- `api/` 对外入口，`Options` 是参数声明处
- `internal/model/` 位姿与关键帧定义，各层共用
- `internal/quat/` 单位四元数，球面插值自动选短弧
- `internal/clip/` 关键帧采样，支持 step / linear / cubic
- `internal/blend/` 位姿加权混合，权重不归一会报错
- `internal/ik/` 两骨解析 IK，超出可达范围报错
- `cmd/goanim/` 命令行，`sample` 子命令导出某时刻的骨骼四元数
- `cmd/fkerr/` 求值顺序实验：骨骼链矩阵连乘 vs 逐个应用的末端位置差
- `docs/fk-roundoff.md` 两种求值顺序的实数域等价性与舍入误差界证明

```
make test
go run ./cmd/goanim sample --t 0.5 --bones 4
go run ./cmd/fkerr --trials 20000
```
