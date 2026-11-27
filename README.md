# goanim

骨骼动画内核，支持关键帧采样、位姿混合与两骨 IK。

- `api/` 对外入口，`Options` 是参数声明处
- `internal/model/` 位姿与关键帧定义，各层共用
- `internal/quat/` 单位四元数，球面插值自动选短弧
- `internal/clip/` 关键帧采样，支持 step / linear / cubic
- `internal/blend/` 位姿加权混合，权重不归一会报错
- `internal/ik/` 两骨解析 IK，超出可达范围报错
- `cmd/goanim/` 命令行，`sample` 子命令导出某时刻的骨骼四元数

```
make test
go run ./cmd/goanim sample --t 0.5 --bones 4
```

## 快照插值误差评测

用等间隔快照 + slerp 代替原曲线的姿态误差评测：误差界 `e ≤ h²M/16`（测地角距离），
反解最大间隔 `h_max = √(16ε/M)`。报告见 [`eval/REPORT.md`](eval/REPORT.md)。

```
go run ./cmd/eval-snapshot          # 三组间隔对照、二阶导差分、超差标注
python3 -I eval/python/crosscheck.py  # 独立 Python 交叉验证
```
