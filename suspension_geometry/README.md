# 悬架几何与整车集成

[项目入口](../README.md) · [结构总览](../PROJECT_STRUCTURE.md) · [车辆参数](../data/README.md) · [测试](../tests/README.md)

本目录包含独立悬架硬点 GUI、运动学和 Ackermann 分析、lookup profile 导出、模型集成及验证入口。

## 使用入口

[launchSuspensionGeometry.m](launchSuspensionGeometry.m)可独立启动 [suspensionGeometryGUI.m](suspensionGeometryGUI.m)，不要求先初始化整车项目。默认输入样例为 [example_hardpoints.csv](example_hardpoints.csv)。

| 阶段 | 真实入口 |
| --- | --- |
| 读取硬点 | [readSuspensionHardpoints.m](readSuspensionHardpoints.m)：支持 CSV、XLSX、MAT 或 table，返回 mm 坐标。 |
| 运动学求解 | [solveSuspensionKinematics.m](solveSuspensionKinematics.m)。 |
| profile 生成 | [createSuspensionKinematicsProfile.m](createSuspensionKinematicsProfile.m)：生成 SI 单位的四轮整车 lookup 数据。 |
| profile 检查与加载 | [validateSuspensionKinematicsProfile.m](validateSuspensionKinematicsProfile.m)、[loadSuspensionKinematicsProfile.m](loadSuspensionKinematicsProfile.m)。 |
| Ackermann 分析 | [calculateSuspensionAckermann.m](calculateSuspensionAckermann.m)、[createSuspensionAckermannTable.m](createSuspensionAckermannTable.m)。 |
| 整车集成 | [importSuspensionKinematics.m](importSuspensionKinematics.m)、[installSuspensionKinematicsModels.m](installSuspensionKinematicsModels.m)、[installSuspensionAckermannModels.m](installSuspensionAckermannModels.m)。 |

## 测试与输出

- [tests/TestSuspensionGeometry.m](tests/TestSuspensionGeometry.m)：几何与 GUI 测试；[runSuspensionGeometryVerification.m](tests/runSuspensionGeometryVerification.m)为验证入口。
- [tests/TestSuspensionAckermann.m](tests/TestSuspensionAckermann.m)、[TestSuspensionAckermannImport.m](tests/TestSuspensionAckermannImport.m)：Ackermann 计算与导入测试。
- [tests/TestSuspensionVehicleIntegration.m](tests/TestSuspensionVehicleIntegration.m)、[runSuspensionVehicleVerification.m](tests/runSuspensionVehicleVerification.m)、[runSuspensionClosedLoopVerification.m](tests/runSuspensionClosedLoopVerification.m)：整车及闭环验证。
- [runSuspensionAckermannVehicleVerification.m](tests/runSuspensionAckermannVehicleVerification.m)、[runSuspensionAckermannControlVerification.m](tests/runSuspensionAckermannControlVerification.m)：Ackermann 整车及控制验证。

本模块的导出与验证产物位于 [results/](results/)。这些文件存在不代表当前代码已通过测试；本次只检查结构与入口。

## 待补充的信息

需补齐硬点命名与坐标系、左右轮镜像条件、输入和 profile 的单位对应、行程范围及插值边界，以及导入参数字典和整车模型时的版本记录。
