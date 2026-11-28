# 数据与参数

[项目入口](../README.md) · [结构总览](../PROJECT_STRUCTURE.md) · [模型](../models/README.md) · [测试](../tests/README.md)

`data/` 保存车辆来源资料、参数字典、轮胎模型数据和赛道原始文件。本页根据当前文件和代码建立导航，不代表参数已经校准或数据已经通过验证。

## 目录与入口

| 位置 | 内容与代码入口 |
| --- | --- |
| [VehicleData.sldd](VehicleData.sldd) | 车辆参数和接口字典（已瘦身至 ~0.54 MB，由 [initProject.m](../scripts/initialization/initProject.m) 等入口读取；`TireDatabase` 已移至 `TireModelData.mat` 按需缓存加载）。 |
| [TireData/](TireData/) | TTC 原始数据（`round_*/*.mat` 与 `*.pdf` 由 Git LFS 托管）、`ttc_inventory.csv` 与拟合数据库 `TireModelData.mat`。 |
| [MotorMaps/](MotorMaps/) | 电机温度工况 MAT 文件、效率资料和技术规格。 |
| [BatteryMaps/](BatteryMaps/) | 电池 ESF 表格（`*.xlsx` 由 Git LFS 托管）和规格资料；导入入口为 [installBatteryMapData.m](../scripts/initialization/installBatteryMapData.m)。 |
| [TrackData/](TrackData/) | 赛道图片、CSV 中心线和像素坐标等来源资料。 |
| [AeroMaps/](AeroMaps/) / [InverterMaps/](InverterMaps/) | 当前未见实际数据文件，保留为来源数据目录。 |

本目录还包含减振器试验资料和悬架转向参数文档；文件内容与参数字典之间的对应关系需由参数维护者补充。

## 参数与轮胎处理

- [listVehicleParameters.m](../scripts/initialization/listVehicleParameters.m)：列出字典中的车辆参数。
- [updateVehicleParameters.m](../scripts/initialization/updateVehicleParameters.m)：更新字典参数，具体行为以函数实现为准。
- [runTirePipeline.m](../scripts/tire/runTirePipeline.m)：轮胎数据处理入口。
- [runTireModelPipelineBatch.m](../scripts/tire/runTireModelPipelineBatch.m)：轮胎模型批处理入口。
- [selectTireProfile.m](../scripts/tire/selectTireProfile.m)：选择轮胎 profile。
- [loadTireDatabase.m](../scripts/tire/loadTireDatabase.m)：按时间戳缓存从 `TireModelData.mat` 懒加载 `TireDatabase`，避免数据字典膨胀。

原始 TTC 数据、拟合数据库和参数字典中的当前选择应分别记录版本；大体积 TTC 原始试验与 `ESF.xlsx` 通过仓库根目录 `.gitattributes` 的 **Git LFS** 规则托管。调整参数前应确认来源、单位和适用工况。

## 关联目录

```text
data/TrackData/             图片、中心线与像素坐标等来源
         ↓ 赛道处理与场景构造
scripts/track/ + scenarios/
         ↕ 按名称加载或保存
trackdata/                  赛道 MAT 文件
         ↓ 仿真和分析
results/                    运行配置、结果与载荷谱
```

| 继续阅读 | 内容 |
| --- | --- |
| [赛道数据](../trackdata/README.md) | 命名 MAT 文件、版本和参数签名检查、模型接口。 |
| [场景](../scenarios/README.md) | 各比赛项目构造入口及赛道来源限制。 |
| [悬架几何](../suspension_geometry/README.md) | 硬点输入、运动学 profile、Ackermann 与整车集成。 |
| [仿真](../simulation/README.md) | 准静态与时域闭环入口。 |
| [结果](../results/README.md) | 仿真记录和载荷谱导出位置。 |

## 待补充的信息

优先补齐参数来源与单位表、轮胎 profile 选择及拟合版本、原始资料与字典参数的对应关系。赛道、悬架和运行结果的详细约定分别维护在对应目录的 README 中。
