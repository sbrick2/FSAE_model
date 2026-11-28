# 测试与验证导航

[项目入口](../README.md) · [结构总览](../PROJECT_STRUCTURE.md) · [数据与参数](../data/README.md)

本页根据现有测试文件和验证函数建立导航。文档索引不表示全部测试已通过，也不表示当前模型已完成验证；以具体测试输出及验证记录为准。

## 测试组织

```text
tests/
├─ *.m                 App、回放、结果保存与分析测试
├─ helpers/            测试数据和回放产物检查辅助函数
├─ battery/、tire/      部件测试
├─ path_tracking/      场景与赛道接口测试
├─ quasi_static/       求解链、驾驶员、圈速及跨模型验证
├─ torque_vectoring/   扭矩矢量配对验证和 wrapper 模型
├─ unified_control/    控制分配函数及闭环 MIL 验证
├─ vehicle_10dof/      车辆 10DOF 与悬架验证
└─ vehicle_dynamics/   大转角运动学测试

suspension_geometry/tests/  独立悬架工具及整车集成测试
```

## 统一运行入口

打开工程后，可使用 [runAllTests.m](runAllTests.m) 一键运行分层测试：

```matlab
results = runAllTests();                                  % 默认快速单元测试套件（46 个测试文件）
results = runAllTests(Suite = "ui");                      % App 与回放界面测试（2 个测试文件）
results = runAllTests(Suite = "integration");             % 闭环与重负载集成测试（6 个测试文件）
results = runAllTests(Suite = "all", FailOnError = true); % 全量并在失败时报错
```

## 单元测试入口

| 主题 | 代表文件 |
| --- | --- |
| 工程与审计回归 | [P0RegressionTest.m](P0RegressionTest.m)、[P1RegressionTest.m](P1RegressionTest.m)、[P2RegressionTest.m](P2RegressionTest.m)、[Batch1AuditRegressionTest.m](Batch1AuditRegressionTest.m)、[Batch2AuditRegressionTest.m](Batch2AuditRegressionTest.m)、[Batch3AuditRegressionTest.m](Batch3AuditRegressionTest.m)。 |
| 电池与轮胎 | [BatteryPackVoltageTest.m](../tests/battery/BatteryPackVoltageTest.m)、[TireRoadSurfaceTest.m](../tests/tire/TireRoadSurfaceTest.m)、[TireModelPreviewTest.m](../tests/tire/TireModelPreviewTest.m)（轮胎 APP 预览与选择保存）。 |
| 赛道数据与场景 | [TrackDataInterfaceTest.m](../tests/path_tracking/TrackDataInterfaceTest.m)、[TrackScenarioTest.m](../tests/path_tracking/TrackScenarioTest.m)。 |
| 大转角与悬架 | [HighSteeringKinematicsTest.m](../tests/vehicle_dynamics/HighSteeringKinematicsTest.m)、[Vehicle10DOFSuspensionTest.m](../tests/vehicle_10dof/Vehicle10DOFSuspensionTest.m)。 |
| 准静态与守恒 | [QuasiStaticRegressionTest.m](../tests/quasi_static/QuasiStaticRegressionTest.m)、[QuasiStaticRobustnessTest.m](../tests/quasi_static/QuasiStaticRobustnessTest.m)、[LoadTransferConservationTest.m](../tests/quasi_static/LoadTransferConservationTest.m)、[runGearRatioBoundaryVerification.m](../tests/quasi_static/runGearRatioBoundaryVerification.m)。 |
| 驾驶员与控制 | [LTVMPCDriverTest.m](../tests/quasi_static/LTVMPCDriverTest.m)、[MechanicalDriverPhysicsTest.m](../tests/quasi_static/MechanicalDriverPhysicsTest.m)、[MechanicalActuatorDriverTest.m](../tests/quasi_static/MechanicalActuatorDriverTest.m)、[AdaptiveAutocrossQualificationTest.m](../tests/quasi_static/AdaptiveAutocrossQualificationTest.m)。 |
| 圈速结果与参考速度 | [LapResultSchemaTest.m](../tests/quasi_static/LapResultSchemaTest.m)、[LapCompletionTest.m](../tests/quasi_static/LapCompletionTest.m)、[ReferenceSpeedQualificationTest.m](../tests/quasi_static/ReferenceSpeedQualificationTest.m)。 |

完整文件列表以 [tests/quasi_static/](../tests/quasi_static/) 等源码目录为准；上表用于定位主题，不是测试覆盖率清单。

## 整车与控制验证函数

| 入口 | 代码声明的验证范围 |
| --- | --- |
| [runQuasiStaticVerification.m](../tests/quasi_static/runQuasiStaticVerification.m) | 合成车辆参数和所选 TTC 轮胎下的守恒、GGV、速度规划、参数扫描与时域交叉检查链路；不能直接作为实车性能报告。 |
| [runQuasiStaticTimeDomainCrossValidation.m](../tests/quasi_static/runQuasiStaticTimeDomainCrossValidation.m) | 准静态与时域交叉验证入口。 |
| [runDriverTrackComparison.m](../tests/quasi_static/runDriverTrackComparison.m) | 多驾驶员、多赛道和动力学模型组合比较。 |
| [runMinimumTimeVerification.m](../tests/quasi_static/runMinimumTimeVerification.m) | 默认覆盖五类赛道的 adaptive_autocross / 10DOF 完整工况，并检查完成及物理资格条件。 |
| [runLTVMPCVerification.m](../tests/quasi_static/runLTVMPCVerification.m) | LTV MPC 控制器约定与闭环检查；默认 `FullLap=false`。 |
| [runDriverRuntimeBenchmark.m](../tests/quasi_static/runDriverRuntimeBenchmark.m) | 驾驶员运行性能基准入口。 |
| [runTireControlConsistencyVerification.m](../tests/tire/runTireControlConsistencyVerification.m) | MF62 / 松弛轮胎同配置配对仿真、松弛长度敏感性与稳态预测近似诊断；默认完整赛事。 |
| [runTorqueVectoringVerification.m](../tests/torque_vectoring/runTorqueVectoringVerification.m) | TTC/MF 轮胎模型下 TV0 / TV1 配对仿真，比较横摆、跟踪、能量等指标。 |
| [runUnifiedControlFunctionVerification.m](../tests/unified_control/runUnifiedControlFunctionVerification.m) | 统一控制分配函数验证。 |
| [runUnifiedControlVerification.m](../tests/unified_control/runUnifiedControlVerification.m) | 函数验证与 10DOF 闭环 MIL 验证。 |
| [runVehicle10DOFVerification.m](../tests/vehicle_10dof/runVehicle10DOFVerification.m) | 10DOF 车辆模型、静动态载荷及 7DOF 等效性验证。 |

扭矩矢量与统一控制各有 wrapper 模型：[TorqueVectoringAllocatorTestWrapper.slx](../tests/torque_vectoring/TorqueVectoringAllocatorTestWrapper.slx)、[TorqueAllocatorTestWrapper.slx](../tests/unified_control/TorqueAllocatorTestWrapper.slx)。各 runner 的参数、默认工况及保存行为应先查阅函数开头的 `arguments` 和实现。

## App、回放与分析结果

- 仿真与回放 App：[FSAESimulationAppTest.m](../tests/FSAESimulationAppTest.m)、[FSAERaceReplayAppTest.m](../tests/FSAERaceReplayAppTest.m)。
- 回放数据与后台导出：[RaceReplayDataTest.m](../tests/RaceReplayDataTest.m)、[RaceReplayBackgroundExportTest.m](../tests/RaceReplayBackgroundExportTest.m)。
- 编码器与任务消息：[RaceReplayEncoderSelectionTest.m](../tests/RaceReplayEncoderSelectionTest.m)、[RaceReplayJobMessageTest.m](../tests/RaceReplayJobMessageTest.m)。
- 保存与分析：[SaveLapSimulationResultsTest.m](../tests/SaveLapSimulationResultsTest.m)、[RacecarAnalysisComparisonTest.m](../tests/RacecarAnalysisComparisonTest.m)、[FSAETrackSummaryTest.m](../tests/FSAETrackSummaryTest.m)、[BrakeThermalLoadSpectrumTest.m](../tests/BrakeThermalLoadSpectrumTest.m)。
- 源码缓存失效与输入快照：[SimulationProvenanceTest.m](../tests/SimulationProvenanceTest.m)；轮胎参考力、长度倍率及配对资格：[TireControlConsistencyTest.m](../tests/tire/TireControlConsistencyTest.m)。
- 辅助入口：[tests/helpers/](../tests/helpers/)包含回放样例结果、截图 smoke 和导出产物检查函数。

## 独立悬架验证

| 位置 | 入口 |
| --- | --- |
| 几何与 GUI | [TestSuspensionGeometry.m](../suspension_geometry/tests/TestSuspensionGeometry.m)、[runSuspensionGeometryVerification.m](../suspension_geometry/tests/runSuspensionGeometryVerification.m)。 |
| 硬点与 Ackermann | [TestSuspensionAckermann.m](../suspension_geometry/tests/TestSuspensionAckermann.m)、[TestSuspensionAckermannImport.m](../suspension_geometry/tests/TestSuspensionAckermannImport.m)。 |
| 整车及闭环 | [TestSuspensionVehicleIntegration.m](../suspension_geometry/tests/TestSuspensionVehicleIntegration.m)、[runSuspensionVehicleVerification.m](../suspension_geometry/tests/runSuspensionVehicleVerification.m)、[runSuspensionClosedLoopVerification.m](../suspension_geometry/tests/runSuspensionClosedLoopVerification.m)。 |
| Ackermann 整车及控制 | [runSuspensionAckermannVehicleVerification.m](../suspension_geometry/tests/runSuspensionAckermannVehicleVerification.m)、[runSuspensionAckermannControlVerification.m](../suspension_geometry/tests/runSuspensionAckermannControlVerification.m)。 |

## 夹具、报告与预留目录

[tests/quasi_static/fixtures/](../tests/quasi_static/fixtures/)保存机械驾驶员相关 MAT 夹具。测试输入应与生成结果分开；不要将历史 MAT 或图片的存在作为当前测试成功的证据。

部分 runner 将报告写入 `tests/quasi_static/results/`、`tests/torque_vectoring/results/`、`tests/unified_control/results/`、`tests/vehicle_10dof/results/`。独立悬架验证使用 `suspension_geometry/results/`，LTV MPC 验证入口还会创建 `results/ltv_mpc/`。具体输出以各函数实现为准。

## 后续补充

建议补齐 MATLAB / 工具箱依赖、初始化前置条件、快速检查与完整验证的推荐命令、运行耗时、验收阈值及报告字段。验证记录应注明代码版本、参数字典、轮胎与赛道版本、命令、执行时间和失败项，再链接到实际报告。
