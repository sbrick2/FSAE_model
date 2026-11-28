# 场景导航

[项目入口](../README.md) · [结构总览](../PROJECT_STRUCTURE.md) · [赛道数据](../trackdata/README.md) · [仿真](../simulation/README.md)

`scenarios/` 按比赛项目和驾驶员输入组织场景构造函数。赛道几何处理位于 [scripts/track/](../scripts/track/)，可复用的命名 MAT 文件位于 [trackdata/](../trackdata/README.md)。

## 构造入口

| 目录 | 函数与用途 |
| --- | --- |
| [Acceleration/](Acceleration/) | [createPathTrackingAccelerationScenario.m](Acceleration/createPathTrackingAccelerationScenario.m)：75 m 直线加速。 |
| [Autocross/](Autocross/) | [createPathTrackingAutocrossScenario.m](Autocross/createPathTrackingAutocrossScenario.m)：默认使用耐久赛图片生成约 1 km 代理赛道。 |
| [Endurance/](Endurance/) | [createPathTrackingEnduranceScenario.m](Endurance/createPathTrackingEnduranceScenario.m)：耐久赛场景。 |
| [FSG2026/](FSG2026/) | [createPathTrackingFSG2026Scenario.m](FSG2026/createPathTrackingFSG2026Scenario.m)：读取 FSG2026 中心线和像素 CSV。 |
| [Skidpad/](Skidpad/) | [createPathTrackingSkidpadScenario.m](Skidpad/createPathTrackingSkidpadScenario.m)：八字绕环场景。 |
| [Braking/](Braking/) | [createPathTrackingBrakingScenario.m](Braking/createPathTrackingBrakingScenario.m)：加速到 100 km/h 后制动至停止。 |
| [DriverInputs/](DriverInputs/) | [createPathTrackingDriverCommandScenarios.m](DriverInputs/createPathTrackingDriverCommandScenarios.m)：驾驶员指令场景。 |

`OpenLoopTests/` 当前没有文件，保留为场景目录。

## 数据来源与假设

Autocross 默认几何来源为 2024 FSEC 耐久赛手册图片，代码将其作为 Autocross 仿真代理赛道。图片资源位于 [Endurance/assets/](Endurance/assets/)。

FSG2026 输入位于 [data/TrackData/](../data/TrackData/)，包括中心线、像素坐标和原图；其 3 m 车道宽是仿真假设。修改来源或采样配置时应同步核对生成赛道的参数签名。

## 验证与后续说明

[TrackScenarioTest.m](../tests/path_tracking/TrackScenarioTest.m)和[测试导航](../tests/README.md)提供相关验证入口。本次目录检查没有执行场景或验证几何。

各场景后续应就近补充初始状态、环境、方向、圈数与结束条件，以及来源版本、坐标系和宽度假设。
