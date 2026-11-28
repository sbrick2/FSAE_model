# 模型与算法导航

[文档总入口](../README.md) · [项目结构总览](../PROJECT_STRUCTURE.md)

本页按当前目录和模型选择代码梳理 Simulink 模型与 MATLAB 算法的对应入口。模型存在于仓库，不表示已经完成仿真验证。

## 模型层次

| 层次 | 目录 | 当前内容 |
| --- | --- | --- |
| 顶层闭环 | [models/top](../models/top/) | 10 个活跃顶层闭环模型：路径跟踪、力矩矢量、统一控制、制动（7DOF/10DOF）、自适应驾驶员（7DOF/10DOF）和 LTV MPC（7DOF/10DOF） |
| 整车 Plant | [models/plant](../models/plant/) | `VehiclePlant`、`VehiclePlant10DOF`（直接由 `SuspensionDynamics` 提供轮载，已移除废弃 `LoadTransferModel` 冗余块）及 `Vehicle7DOF`、`Vehicle10DOF` |
| 驾驶员 | [models/driver](../models/driver/) | 路径跟踪、力矩矢量、统一控制、自适应、LTV MPC 和制动驾驶员模型 |
| 控制器 | [models/controller](../models/controller/) | 车辆控制（含扭矩矢量与统一控制）、横摆控制、轮端力矩分配及机械控制接口 |
| 车辆部件 | [models/components](../models/components/) | 轮胎、气动、载荷转移、动力总成、电池包与 10DOF 传感器/滑移运动学组件 |
| 模型库预留 | [models/libraries](../models/libraries/) | 当前只有 `.gitkeep` |

建议先看顶层模型，再沿 Plant、驾驶员和控制器定位实现。具体模型引用关系仍应以模型实际内容为准。

## 运行时模型选择

选择入口是 [resolveVehicleDynamicsModel.m](../scripts/simulation/resolveVehicleDynamicsModel.m) 与 [resolveLapModelSelection.m](../scripts/simulation/resolveLapModelSelection.m)。

| 动力学选项 | 基础顶层模型 | Plant 包装 | 动力学核心 |
| --- | --- | --- | --- |
| `7DOF` | `FSAE_TorqueVectoring_ClosedLoop` | `VehiclePlant` | `Vehicle7DOF` |
| `10DOF` | `FSAE_Vehicle10DOF_ClosedLoop` | `VehiclePlant10DOF` | `Vehicle10DOF` |

驾驶员或赛事配置会进一步改写顶层模型选择：

| 配置 | 顶层模型 | 驾驶员模型 | 控制器模型 |
| --- | --- | --- | --- |
| `reference_speed` | 使用上表基础模型 | `TorqueVectoringPathTrackingDriver` | `TorqueVectoringVehicleController` |
| `adaptive_autocross` | `FSAE_AdaptiveAutocross_7DOF/10DOF` | `AdaptiveAutocrossDriver` | `MechanicalControlVehicleController` |
| `ltv_mpc` | `FSAE_LTVMPC_7DOF/10DOF` | `LTVMPCPathTrackingDriver` | `MechanicalControlVehicleController` |
| `braking` 赛事 | `FSAE_Braking_7DOF/10DOF` | `BrakingTestDriverModel` | `MechanicalControlVehicleController` |

上表斜杠表示两份模型名，按动力学选项取其中一个。制动赛事在选择函数中优先匹配。

## 驾驶员与控制算法

| 主题 | MATLAB 入口 | 查阅目的 |
| --- | --- | --- |
| 自适应驾驶员 | [AdaptivePredictiveDriver.m](../scripts/path_tracking/AdaptivePredictiveDriver.m)、[fsaeAdaptiveAutocrossDriverCore.m](../scripts/path_tracking/fsaeAdaptiveAutocrossDriverCore.m) | 自适应预测与模型调用接口 |
| LTV MPC 驾驶员 | [LTVMPCDriver.m](../scripts/path_tracking/LTVMPCDriver.m)、[ltvMPCControl.m](../scripts/path_tracking/ltvMPCControl.m) | 线性时变预测控制实现 |
| 机械预测驾驶员 | [MechanicalPredictiveDriver.m](../scripts/path_tracking/MechanicalPredictiveDriver.m)、[MechanicalActuatorPredictiveDriver.m](../scripts/path_tracking/MechanicalActuatorPredictiveDriver.m) | 机械与执行器预测相关实现 |
| 制动驾驶员 | [BrakingTestDriver.m](../scripts/path_tracking/BrakingTestDriver.m) | 制动测试驾驶员实现 |
| 力矩矢量 | [scripts/torque_vectoring](../scripts/torque_vectoring/) | 横摆控制与四轮力矩分配 |
| 统一控制 | [scripts/unified_control](../scripts/unified_control/) | 轮端约束、轮胎力投影与执行器混合 |

完整驾驶员算法集中在 [scripts/path_tracking](../scripts/path_tracking/)。算法文件存在不代表它被当前配置选用；先通过模型选择函数确认运行路线。

## 部件和参数入口

| 主题 | 入口 |
| --- | --- |
| 轮胎模型与 TTC 数据处理 | [scripts/tire](../scripts/tire/) |
| 轮胎模型构建 | [buildTireModels.m](../scripts/initialization/buildTireModels.m) |
| 10DOF 悬架动力学 | [scripts/vehicle_10dof](../scripts/vehicle_10dof/) |
| 悬架几何和运动学 | [suspension_geometry](../suspension_geometry/) |
| 车辆参数及 Bus 字典 | [VehicleData.sldd](../data/VehicleData.sldd) |
| 参数查询与更新 | [listVehicleParameters.m](../scripts/initialization/listVehicleParameters.m)、[updateVehicleParameters.m](../scripts/initialization/updateVehicleParameters.m) |
| 项目初始化及模型构建工具 | [scripts/initialization](../scripts/initialization/) |

`build*`、`install*` 和参数更新函数可能写入模型或数据字典，使用前应阅读函数说明及其输入。

## 相关测试入口

| 主题 | 目录 |
| --- | --- |
| 路径跟踪及赛道接口 | [tests/path_tracking](../tests/path_tracking/) |
| 力矩矢量 | [tests/torque_vectoring](../tests/torque_vectoring/) |
| 统一控制 | [tests/unified_control](../tests/unified_control/) |
| 10DOF 悬架 | [tests/vehicle_10dof](../tests/vehicle_10dof/) |
| 轮胎与路面 | [tests/tire](../tests/tire/) |
| 电池 | [tests/battery](../tests/battery/) |
| 悬架几何 | [suspension_geometry/tests](../suspension_geometry/tests/) |

测试目录用于定位验证代码，本次结构检查未执行测试。

## 后续文档待补充

- 各顶层模型的实际引用图、Bus 接口和信号单位。
- 7DOF 与 10DOF 的状态定义、动力学假设和适用范围。
- 控制模式、驾驶员参数及车辆部件的标定来源。
- 对应测试的运行条件、验收准则和可追溯结果。

运行脚本与结果入口见 [仿真与结果导航](../simulation/README.md)。
