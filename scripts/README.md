# 公共算法与工程脚本

[返回项目入口](../README.md) · [项目结构](../PROJECT_STRUCTURE.md)

`scripts/` 保存供模型、App 和用户运行脚本调用的公共函数。面向使用者的仿真入口集中在 [simulation/](../simulation/README.md)，模型分层见 [models/](../models/README.md)。

## 目录导航

| 目录 | 职责与代表入口 |
| --- | --- |
| [initialization/](initialization/) | 工程初始化、参数安装与模型构建；[initProject.m](initialization/initProject.m)、[setupProject.m](initialization/setupProject.m) |
| [track/](track/) | 赛道生成、来源提取、几何接口与投影；[loadOrCreatePathTrackingTrackData.m](track/loadOrCreatePathTrackingTrackData.m) |
| [tire/](tire/) | TTC 导入、拟合、轮胎模型计算、数据库按需加载（[loadTireDatabase.m](tire/loadTireDatabase.m)）与数据安装；[selectTireProfile.m](tire/selectTireProfile.m) |
| [ggv/](ggv/) | 稳态求解、GGV 包络、气动扫描校验（[validateAeroSweepPaths.m](ggv/validateAeroSweepPaths.m)）和参数扫描；[generateGGV.m](ggv/generateGGV.m) |
| [lap_time/](lap_time/) | 速度剖面与圈速计算；[calculateSpeedProfile.m](lap_time/calculateSpeedProfile.m) |
| [path_tracking/](path_tracking/) | 自适应、LTV MPC、机械预测驾驶员及路径跟踪实现 |
| [torque_vectoring/](torque_vectoring/) | 横摆控制与轮端扭矩分配 |
| [unified_control/](unified_control/) | 轮胎约束、执行器混合与统一分配 |
| [vehicle_10dof/](vehicle_10dof/) | 10DOF 悬架动力学与参数安装 |
| [simulation/](simulation/) | 配置、场景、顶层模型选择、结果采集与保存 |
| [reporting/](reporting/) | 信号整理、元数据查询（[getLapResultSignalInfo.m](reporting/getLapResultSignalInfo.m)）、结果比较以及电机和制动载荷谱导出 |
| [replay/](replay/) | 回放数据、帧绘制、进程管理与视频导出 |

## 查找实现

- 调整仿真模型选择：[resolveLapModelSelection.m](simulation/resolveLapModelSelection.m)。
- 调整配置默认值：[createLapSimulationConfig.m](simulation/createLapSimulationConfig.m)。
- 检查结果保存规则：[saveLapSimulationResults.m](simulation/saveLapSimulationResults.m)。
- 检查运行来源及实际参数：[createSimulationProvenance.m](simulation/createSimulationProvenance.m)；GGV 缓存身份：[createGGVCacheSignature.m](ggv/createGGVCacheSignature.m)。
- 对比轮胎瞬态与稳态预测：[deriveTirePredictionDiagnostics.m](simulation/deriveTirePredictionDiagnostics.m)、[compareTireControlResults.m](reporting/compareTireControlResults.m)。
- 查询或更新车辆参数：[listVehicleParameters.m](initialization/listVehicleParameters.m)、[updateVehicleParameters.m](initialization/updateVehicleParameters.m)。

## 文档扩展

算法或公共接口的详细说明宜放在对应子目录，并在本页增加导航。参数来源见 [data/](../data/README.md)，已有验证入口见 [tests/](../tests/README.md)。

本页依据目录与代码入口整理，未执行算法、参数更新或仿真。
