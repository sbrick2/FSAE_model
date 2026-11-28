# 仿真与结果导航

[文档总入口](../README.md) · [项目结构总览](../PROJECT_STRUCTURE.md)

本页汇总现有 GUI、用户脚本、算法和结果入口。这里的调用关系来自静态代码检查，本次没有执行 MATLAB、仿真或视频导出。

子目录入口：[准静态分析](quasi_static/README.md) · [时域闭环仿真](time_domain_closed_loop/README.md)。

## 图形界面入口

| 用途 | 启动函数 | 实现 |
| --- | --- | --- |
| 整车仿真、准静态分析与结果比较 | [tools/launchFSAESimulationApp.m](../tools/launchFSAESimulationApp.m) | [apps/FSAESimulationApp.m](../apps/FSAESimulationApp.m) |
| 已保存结果的比赛回放 | [tools/launchFSAERaceReplay.m](../tools/launchFSAERaceReplay.m) | [apps/FSAERaceReplayApp.m](../apps/FSAERaceReplayApp.m) |
| 悬架几何工具 | [launchSuspensionGeometry.m](../suspension_geometry/launchSuspensionGeometry.m) | [suspension_geometry](../suspension_geometry/) |

启动函数当前位于 `tools/`，调用前需使相应函数位于 MATLAB 路径中。GUI 根据界面配置调用下表中的用户脚本。

## 用户脚本

| 任务 | 脚本入口 | 输入与输出位置 |
| --- | --- | --- |
| 时域闭环圈速 | [runLapSimulation.m](../simulation/time_domain_closed_loop/simulation/runLapSimulation.m) | 车辆字典、赛事和驾驶员配置 → `results/time_domain_closed_loop` |
| 生成 GGV | [plotCurrentGGV3D.m](../simulation/quasi_static/simulation/plotCurrentGGV3D.m) | 当前车辆字典 → `results/quasi_static/ggv` |
| 准静态圈速 | [runQuasiStaticLapTime.m](../simulation/quasi_static/simulation/runQuasiStaticLapTime.m) | 已保存 GGV、赛事配置 → `results/quasi_static/lap_time` |
| 准静态参数扫描 | [runLapTimeParameterSweep.m](../simulation/quasi_static/simulation/runLapTimeParameterSweep.m) | 当前车辆字典、参数范围 → `results/quasi_static/parameter_sweep` |

上述 `.m` 文件是带用户配置区的脚本。直接运行前先阅读配置区；GUI 通过脚本预留的配置变量传入界面选项。

## 时域闭环调用路线

1. [createLapSimulationConfig.m](../scripts/simulation/createLapSimulationConfig.m) 定义规范默认配置。
2. [runLapSimulation.m](../simulation/time_domain_closed_loop/simulation/runLapSimulation.m) 初始化项目、读取参数并组织仿真。
3. [createLapScenario.m](../scripts/simulation/createLapScenario.m) 生成赛事和赛道场景。
4. [resolveLapModelSelection.m](../scripts/simulation/resolveLapModelSelection.m) 按动力学、驾驶员和赛事选择模型。
5. [createLapSimulationInput.m](../scripts/simulation/createLapSimulationInput.m) 形成仿真输入。
6. [collectLapSimulationResults.m](../scripts/simulation/collectLapSimulationResults.m) 整理结果信号。
7. [saveLapSimulationResults.m](../scripts/simulation/saveLapSimulationResults.m) 保存规范结果及摘要。

模型层次与驾驶员算法入口见 [模型与算法导航](../models/README.md)。赛事定义在 [scenarios](../scenarios/)，赛道处理函数在 [scripts/track](../scripts/track/)。

## 准静态分析调用路线

- GGV：当前车辆参数 → [createQuasiStaticConfiguration.m](../scripts/ggv/createQuasiStaticConfiguration.m) → [generateGGV.m](../scripts/ggv/generateGGV.m) / [solveSteadyState.m](../scripts/ggv/solveSteadyState.m)。
- 圈速：已有 GGV + 赛道 → [calculateSpeedProfile.m](../scripts/lap_time/calculateSpeedProfile.m) → [calculateLapTime.m](../scripts/lap_time/calculateLapTime.m)。
- 扫描：[runLapTimeParameterSweep.m](../simulation/quasi_static/simulation/runLapTimeParameterSweep.m) 配置参数组合，并调用 [scripts/ggv](../scripts/ggv/) 中的扫描实现。

准静态圈速脚本读取已有 GGV，不重新生成 GGV。参数扫描与 GGV 生成脚本包含并行计算逻辑；具体环境条件尚未在本次检查中验证。

## 结果文件与分析

时域结果默认目录为 `results/time_domain_closed_loop/<event>/<timestamp>_<run_name>/`。

| 文件 | 内容 |
| --- | --- |
| `TimeDomain-<track>-<save_time>.mat` | 规范结果，变量名固定为 `result` |
| `run_config.json` | 运行配置和场景元数据 |
| `simulation_summary.json` | 状态、指标摘要和缺失信号等信息 |
| `TimeDomain-<track>-<save_time>.fig` / `.png` | 按配置保存的最终赛道图 |
| `TimeDomainRaw-<track>-<save_time>.mat` | 仅启用原始输出保存时生成 |

结果文件统一采用全英文 `Method-TrackName-SaveTime`。方法名为 `TimeDomain`、`QuasiStatic`、`QuasiStaticSweep`；原始输出标记为 `TimeDomainRaw`。赛道名使用实际 `Track.Name`，保留大小写，例如 `HeFei`、`Acceleration75m`；路径禁用字符替换为下划线。保存时间使用上海时区的 `yyyyMMdd_HHmmss_SSS`，例如 `TimeDomain-HeFei-20261028_153000_123.mat`。赛事名和按赛事分组的目录保持不变，历史结果检索兼容旧文件名。

结果约定采用 m、s、m/s、rad 等 SI 单位，四轮顺序为 `[FL, FR, RL, RR]`。保存细节以 [saveLapSimulationResults.m](../scripts/simulation/saveLapSimulationResults.m) 为准。

| 分析用途 | 入口 |
| --- | --- |
| 结果加载、信号查询与比较 | [scripts/reporting](../scripts/reporting/) |
| 时域分析图 | [simulation/time_domain_closed_loop/plotting](../simulation/time_domain_closed_loop/plotting/) |
| 准静态分析图 | [simulation/quasi_static/plotting](../simulation/quasi_static/plotting/) |
| 轮胎特性图 | [simulation/tire/plotting](../simulation/tire/plotting/) |
| 已有运行产物 | [results](../results/) |

## 比赛回放与视频

[launchFSAERaceReplay.m](../tools/launchFSAERaceReplay.m) 接受保存的结果路径或结果结构，构造 [FSAERaceReplayApp.m](../apps/FSAERaceReplayApp.m)。回放应用分为：

- [ReplayModel.m](../apps/+fsaeReplay/+Models/ReplayModel.m)：结果和赛道数据。
- [ReplayViewModel.m](../apps/+fsaeReplay/+ViewModels/ReplayViewModel.m)：采样、播放状态和定位。
- [ReplayView.m](../apps/+fsaeReplay/+Views/ReplayView.m)：界面、绘制和导出交互。

回放准备、帧采样和视频导出实现集中在 [scripts/replay](../scripts/replay/)。编码器选择入口为 [resolveRaceReplayEncoder.m](../scripts/replay/resolveRaceReplayEncoder.m)，同步导出入口为 [exportRaceReplayVideo.m](../scripts/replay/exportRaceReplayVideo.m)。

## 初始化与后续补充

[initProject.m](../scripts/initialization/initProject.m) 打开项目并检查字典 Bus；[setupProject.m](../scripts/initialization/setupProject.m) 会配置项目路径、文件注册与字典，应先阅读其写入行为。

待补充内容：各脚本的最小运行示例、环境依赖清单、默认配置说明、结果字段字典以及异常处理流程。现有测试入口见 [tests](../tests/)；本页不构成测试通过或环境兼容声明。
