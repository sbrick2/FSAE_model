# 时域闭环仿真导航

[返回仿真导航](../README.md) · [项目结构总览](../../PROJECT_STRUCTURE.md)

本目录包含整车时域闭环仿真的用户脚本与分析图入口。

## 运行入口

- [runLapSimulation.m](simulation/runLapSimulation.m)：主脚本，读取配置、生成赛事场景、执行仿真并整理保存结果。
- [launchFSAESimulationApp.m](../../tools/launchFSAESimulationApp.m)：图形界面入口，按界面配置调用主脚本。
- [plotting](plotting/)：圈速、路径跟踪、能量、电机、悬架与控制分配等分析图。

主脚本包含用户配置区；运行前应核对赛事、车辆动力学、驾驶员、仿真和输出配置。

## 配置与实现

| 用途 | 入口 |
| --- | --- |
| 规范默认配置 | [createLapSimulationConfig.m](../../scripts/simulation/createLapSimulationConfig.m) |
| 场景创建 | [createLapScenario.m](../../scripts/simulation/createLapScenario.m) |
| 模型选择 | [resolveLapModelSelection.m](../../scripts/simulation/resolveLapModelSelection.m) |
| 仿真输入 | [createLapSimulationInput.m](../../scripts/simulation/createLapSimulationInput.m) |
| 结果采集 | [collectLapSimulationResults.m](../../scripts/simulation/collectLapSimulationResults.m) |
| 结果保存 | [saveLapSimulationResults.m](../../scripts/simulation/saveLapSimulationResults.m) |

模型与算法的对应关系见 [models/README.md](../../models/README.md)，赛事创建入口位于 [scenarios](../../scenarios/)。

## 结果与回放

默认结果目录为 [results/time_domain_closed_loop](../../results/time_domain_closed_loop/) 下的 `<event>/<timestamp>_<run_name>/`，包含规范 MAT 结果、运行配置及 JSON 摘要，其他文件由输出选项决定。

结果分析工具在 [scripts/reporting](../../scripts/reporting/)；已保存结果可通过 [launchFSAERaceReplay.m](../../tools/launchFSAERaceReplay.m) 打开回放。文件内容与单位约定见 [仿真导航](../README.md)。

新运行还会保存 `provenance.json`：包含 Git 提交及工作区状态、源码/模型和输入文件的
SHA-256、MATLAB 版本、有效配置/参数/场景的哈希。完整的有效参数、配置和场景快照
保存在 MAT 的 `result.Meta.Provenance` 中；文件哈希与实际运行覆盖值分别记录。
GGV 缓存签名包含算法源码内容，算法修改后自动生成新的缓存条目。

轮胎模式 `mf62_relaxation` 支持 `cfg.Vehicle.RelaxationLengthScale=[1,1]`
（纵向、侧向长度倍率），只作用于当次运行。完整对比和敏感性入口见
[松弛轮胎说明](../../data/TireData/relaxation/README.md#回放与控制一致性比较)。

待补充：各驾驶员的最小配置、结果信号字典、终止条件和验证流程。本次结构检查未执行仿真。
