# 赛道数据

[项目入口](../README.md) · [结构总览](../PROJECT_STRUCTURE.md) · [数据来源](../data/README.md) · [场景](../scenarios/README.md)

`trackdata/` 保存供场景构造复用的命名 MAT 赛道文件。图片、CSV 中心线和像素坐标等来源文件位于 [data/TrackData/](../data/TrackData/)。

## 现有赛道文件

| 文件 | 场景入口 |
| --- | --- |
| [acceleration.mat](acceleration.mat) | [直线加速](../scenarios/Acceleration/createPathTrackingAccelerationScenario.m) |
| [autocross.mat](autocross.mat) | [Autocross](../scenarios/Autocross/createPathTrackingAutocrossScenario.m) |
| [endurance.mat](endurance.mat) | [耐久赛](../scenarios/Endurance/createPathTrackingEnduranceScenario.m) |
| [fsg2026.mat](fsg2026.mat) | [FSG2026](../scenarios/FSG2026/createPathTrackingFSG2026Scenario.m) |
| [skidpad.mat](skidpad.mat) | [八字绕环](../scenarios/Skidpad/createPathTrackingSkidpadScenario.m) |

## 加载与接口

[loadOrCreatePathTrackingTrackData.m](../scripts/track/loadOrCreatePathTrackingTrackData.m)按名称加载或生成 `<trackName>.mat`，文件中保存 `track` 和 `metadata`。元数据包含版本、赛道名称和参数签名；不匹配或文件无效时，加载器会重新生成几何。保存行为受 `UseSavedData` 控制。

- [makePathTrackingTrackDataInterface.m](../scripts/track/makePathTrackingTrackDataInterface.m)：构造模型使用的赛道数据和 Bus。
- [makePathTrackingTrackData.m](../scripts/track/makePathTrackingTrackData.m)：赛道数据转换。
- [TrackDataInterfaceTest.m](../tests/path_tracking/TrackDataInterfaceTest.m)：接口容量和字段相关测试。

源几何、场景条件和已生成 MAT 应一起核对。MAT 文件存在不能证明几何正确或场景已通过验证。

## 维护说明

赛道来源、缩放与宽度假设见[场景导航](../scenarios/README.md)。后续需补充坐标系、距离和角度单位、闭合与方向约定，以及签名变化时的更新流程；验证入口见[测试导航](../tests/README.md)。
