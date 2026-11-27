# goanim

骨骼动画内核，支持关键帧采样、位姿混合与两骨 IK。

- `api/` 对外入口，`Options` 是参数声明处
- `internal/model/` 位姿与关键帧定义，各层共用
- `internal/quat/` 单位四元数，球面插值自动选短弧
- `internal/clip/` 关键帧采样，支持 step / linear / cubic
- `internal/blend/` 位姿加权混合，权重不归一会报错
- `internal/ik/` 两骨解析 IK，超出可达范围报错
- `internal/ratelimit/` 角速度上限下的分段速率最优分配，推导与实验见 `artifacts/ratelimit/REPORT.md`
- `cmd/goanim/` 命令行，`sample` 子命令导出某时刻的骨骼四元数
- `cmd/ratelimit/` 合成三组动作，跑两档上限 × 两档段数的分段/单一时速率对照，结果写入 `artifacts/ratelimit/`

```
make test
go run ./cmd/goanim sample --t 0.5 --bones 4
go run ./cmd/ratelimit
```
