# 应用界面

[返回项目入口](../README.md) · [项目结构](../PROJECT_STRUCTURE.md)

`apps/` 保存整车仿真与比赛回放的 MATLAB 界面实现。用户启动入口放在 [tools/](../tools/README.md)，仿真脚本与算法实现分别位于 [simulation/](../simulation/README.md) 和 [scripts/](../scripts/README.md)。

## 主要应用

| 文件 | 职责 | 启动入口 |
| --- | --- | --- |
| [FSAESimulationApp.m](FSAESimulationApp.m) | 主应用入口、生命周期、共享状态和公开接口；功能实现位于 `+fsaeApp/` | [launchFSAESimulationApp.m](../tools/launchFSAESimulationApp.m) |
| [FSAETireModelPanel.m](FSAETireModelPanel.m) | 嵌入式轮胎选择、特性预览和松弛参数查看 | 主 APP 的“轮胎模型”页 |
| [FSAERaceReplayApp.m](FSAERaceReplayApp.m) | 加载圈速结果、控制回放和导出 | [launchFSAERaceReplay.m](../tools/launchFSAERaceReplay.m) |

准静态圈速、参数扫描和 GGV 生成完成后可显示图窗并保存结果。时域仿真在 `Visualization.Enabled = false` 的批处理与界面后台模式下自动在离屏导出最终赛道图并关闭图窗；手动开启可视化后保留最终图窗。

## 主应用内部结构

主类保留原有公开控件属性和配置、结果加载等方法。内部模块通过显式的 MATLAB 类访问权限使用主类状态，不额外保存一份状态。修改功能时可直接定位到下列模块。

| 模块 | 职责 |
| --- | --- |
| [Layout](+fsaeApp/Layout.m) | 主窗口、时域配置区与结果区域布局 |
| [VehicleParameters](+fsaeApp/VehicleParameters.m) | 车辆参数界面、编辑校验及保存 |
| [QuasiStaticLayout](+fsaeApp/QuasiStaticLayout.m) | 准静态配置、历史结果和分析区域布局 |
| [QuasiStaticSimulation](+fsaeApp/QuasiStaticSimulation.m) | 准静态圈速、GGV 配置及运行 |
| [ParameterSweep](+fsaeApp/ParameterSweep.m) | 参数扫描控件、配置及结果绘制 |
| [QuasiStaticResults](+fsaeApp/QuasiStaticResults.m) | 准静态结果索引、加载、摘要及赛道预览 |
| [TimeDomainSimulation](+fsaeApp/TimeDomainSimulation.m) | 时域配置联动、仿真运行及进度 |
| [TimeDomainResults](+fsaeApp/TimeDomainResults.m) | 时域结果索引、加载、摘要及轨迹预览 |
| [Analysis](+fsaeApp/Analysis.m) | 结果比较选择、分析目录及通用分析绘图 |
| [Integrations](+fsaeApp/Integrations.m) | 轮胎、悬架几何及赛事回放子应用联动 |
| [ResultSupport](+fsaeApp/ResultSupport.m) | 结果字段读取、摘要格式化及日志 |

`+fsaeApp` 是 MATLAB 包目录，只需将 `apps/` 加入路径。原启动入口不变；公开控件属性对外仍为只读，内部模块负责更新引用。

## 轮胎模型

打开“轮胎模型”页，选择已安装档案（覆盖 TTC Round 6 / Round 8 / Round 9 轮胎-轮辋数据库）以及 MF62 稳态、MF62 松弛或 TTC 数据映射。
参考 [plotTireModelCharacteristics.m](../simulation/tire/plotting/plotTireModelCharacteristics.m)，界面提供多标签特性视图、9 列定量特性汇总表以及独立多标签图窗导出（“打开独立图窗”）：
- **MF62 稳态 / MF62 松弛**：展示纯纵向力、纯侧向力、纵向/侧向载荷敏感性、外倾角影响、峰值附着-载荷、联合纵向力、联合侧向力、Fx-Fy 力平面、合力系数云图以及固定工况松弛阶跃响应（共 11 个标签页）。
- **TTC 数据映射**：当档案包含完整驱动/制动与联合滑移数据时，直接展示全套 10 项 TTC Map 特性；当档案仅含纯侧向样本（如 16 寸纯侧向胎）时，自动切换为侧向特性与样本覆盖诊断视图（共 8 个标签页）。
- **载荷与平滑控制**：支持设置“基准载荷”或自定义“多载荷列表”（留空按基准载荷自动生成 50%～150% 五档载荷）、外倾角、路面附着缩放、摩擦上限、输运速度以及 Savitzky-Golay 自动平滑开关。

这些工况仅影响此页评估与预览；点击“应用到整车仿真”保存轮胎档案和模型，同步时域页选择，并在默认勾选“应用时同步更新轮胎半径 (自由/有效)”时自动更新 `Tire.EffectiveRadius`、`Tire.UnloadedRadius` 及控制器半径别名，同时刷新“车辆参数”页。
已有 GGV 文件保留其生成时的轮胎参数，更换轮胎后需重新生成。
制动项目维持仅允许 MF62 稳态或松弛模型的限制。

页面底部标签页同时展示定量特性汇总表（峰值力、峰值 μ、峰值滑移位置及滑移/侧偏刚度）、数据来源说明及松弛长度表。
MF62 松弛模型的稳态极限与 MF62 一致；阶跃预览采用固定载荷、速度的一阶解析响应，
纵向松弛长度为等效数据与胎体刚度假设得到的估算初值，详见
[松弛模型说明](../data/TireData/relaxation/README.md)。

## 回放内部结构

```text
apps/
├── FSAESimulationApp.m
├── FSAERaceReplayApp.m
└── +fsaeReplay/
    ├── +Models/ReplayModel.m
    ├── +ViewModels/ReplayViewModel.m
    └── +Views/ReplayView.m
```

- [ReplayModel](+fsaeReplay/+Models/ReplayModel.m)：回放数据与状态。
- [ReplayViewModel](+fsaeReplay/+ViewModels/ReplayViewModel.m)：回放交互及界面状态协调。
- [ReplayView](+fsaeReplay/+Views/ReplayView.m)：回放界面与显示。
- [scripts/replay/](../scripts/replay/)：数据准备、帧采样、绘制及视频导出函数。

## 相关导航

界面测试位于 [tests/](../tests/README.md)，包括 [FSAESimulationAppTest.m](../tests/FSAESimulationAppTest.m) 和 [FSAERaceReplayAppTest.m](../tests/FSAERaceReplayAppTest.m)。轮胎预览与隔离字典保存测试见 [TireModelPreviewTest.m](../tests/tire/TireModelPreviewTest.m)；界面回归不代表完整赛道仿真验证。

后续可在本目录补充界面操作流程、参数与脚本配置的映射，并从本页添加链接。
