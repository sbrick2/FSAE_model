# 准静态分析导航

[返回仿真导航](../README.md) · [项目结构总览](../../PROJECT_STRUCTURE.md)

本目录包含准静态 GGV、赛事时间和参数扫描的用户脚本，以及相关绘图入口。

## 用户脚本

| 任务 | 入口 | 主要行为 |
| --- | --- | --- |
| 生成 GGV | [plotCurrentGGV3D.m](simulation/plotCurrentGGV3D.m) | 读取当前车辆字典，生成并保存 GGV |
| 赛事时间 | [runQuasiStaticLapTime.m](simulation/runQuasiStaticLapTime.m) | 读取已有 GGV，计算赛道速度剖面及赛事时间 |
| 参数扫描 | [runLapTimeParameterSweep.m](simulation/runLapTimeParameterSweep.m) | 按参数范围生成组合，并行计算准静态工况 |

这些入口是脚本，运行前需阅读文件内的用户配置区。赛事时间脚本不重新生成 GGV。

## 算法与数据入口

- [scripts/ggv](../../scripts/ggv/)：车辆配置、稳态求解、GGV 生成及参数扫描。
- [scripts/lap_time](../../scripts/lap_time/)：速度剖面、圈速积分和赛事计时指标。
- [VehicleData.sldd](../../data/VehicleData.sldd)：当前车辆参数与接口字典。
- [scenarios](../../scenarios/)：赛事场景创建函数。
- [plotting](plotting/)：准静态结果、参数轨迹和赛道参数图。

## 结果与验证入口

默认结果分别写入 [results/quasi_static](../../results/quasi_static/) 下的 `ggv`、`lap_time/<event>` 和 `parameter_sweep/<event>`。

圈速结果文件名为 `QuasiStatic-<track>-<save_time>.mat` / `.fig`；参数扫描结果为 `QuasiStaticSweep-<track>-<save_time>.mat` / `.csv` / `.fig`。`<track>` 取实际 `Track.Name` 并保留大小写，例如 `HeFei`；保存时间为上海时区的 `yyyyMMdd_HHmmss_SSS`。扫描参数保存在结果数据中，赛事字段和目录分组保持不变。

[tests/quasi_static](../../tests/quasi_static/) 保存相关测试、验证及交叉验证脚本。测试文件存在不代表已经执行或通过；本次仅检查结构。

待补充：最小运行示例、参数边界、GGV 缓存规则及验收准则。

GGV 新结果在 `runMetadata.Provenance` 保存有效参数、轮胎 profile、源码指纹和
输入文件哈希；参数扫描同样保存基准参数、扫描设置及轨迹的来源信息。
准静态圈速结果的 `Provenance` 指向实际加载的 GGV 文件，并继承该文件已有的
来源记录，不把当前字典误认为历史 GGV 的生成参数。旧 GGV 仍可加载，缺失的
历史来源信息保持未知。
