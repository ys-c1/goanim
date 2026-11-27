# goanim

骨骼动画内核，支持关键帧采样、位姿混合与两骨 IK。

- `api/` 对外入口，`Options` 是参数声明处
- `internal/model/` 位姿与关键帧定义，各层共用
- `internal/quat/` 单位四元数，球面插值自动选短弧
- `internal/clip/` 关键帧采样，支持 step / linear / cubic
- `internal/blend/` 位姿加权混合，权重不归一会报错
- `internal/ik/` 两骨解析 IK，超出可达范围报错
- `internal/lod/` LOD 屏幕像素误差与切换距离：近轴闭式反解、FK 实测、二分标定
- `cmd/goanim/` 命令行，`sample` 子命令导出某时刻的骨骼四元数
- `cmd/lodanalysis/` 高/低精度剪辑的屏幕误差分析，导出 `artifacts/lod/` 数据表
- `docs/lod_switch_distance.md` 切换距离推导、三 FOV×两画幅对照与切早判定

```
make test
go run ./cmd/goanim sample --t 0.5 --bones 4
go run ./cmd/lodanalysis          # 生成 artifacts/lod/*.csv
```
