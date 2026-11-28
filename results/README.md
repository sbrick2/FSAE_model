# 仿真结果与分析产物

[项目入口](../README.md) · [结构总览](../PROJECT_STRUCTURE.md) · [仿真入口](../simulation/README.md) · [测试](../tests/README.md)

`results/` 保存本机生成的整车仿真、准静态分析、部件分析和载荷谱导出。目录根据当前实际文件整理；历史结果存在不代表当前版本已完成验证。

## 现有分组

| 目录 | 内容 |
| --- | --- |
| `quasi_static/` | GGV、圈速和参数扫描，分别位于 `ggv/`、`lap_time/`、`parameter_sweep/`（运行时生成，默认不纳入 Git）。 |
| `time_domain_closed_loop/` | 按场景与运行目录保存时域闭环结果；常见文件为 `run_config.json`、`simulation_summary.json`、`TimeDomain-<track>-<save_time>.mat`。结果文件名采用全英文“方法-赛道名-保存时间”，时间格式为上海时区 `yyyyMMdd_HHmmss_SSS`。 |
| `brake_load_spectrum/` | 运行时按需生成的制动力矩、热流密度、制动载荷谱与前制动盘热流功率汇总（`front_disc_heat_flow_W/`）。 |
| `motor_load_spectrum/` | 运行时按需生成的电机工作点、扭矩分布和载荷谱（提取函数见 [extractMotorLoadSpectrum.m](../scripts/reporting/extractMotorLoadSpectrum.m)）。 |
| `wheel_force_peaks/` | 运行时按需生成的轮胎力峰值汇总 CSV / JSON。 |
| `tire/` | 轮胎处理和分析输出。 |

## 相关代码与其他结果位置

- 整车运行、准静态分析和绘图入口见[仿真导航](../simulation/README.md)。
- 电机与制动载荷谱提取源码位于 [scripts/reporting/](../scripts/reporting/)（如 [extractMotorLoadSpectrum.m](../scripts/reporting/extractMotorLoadSpectrum.m)、[extractBrakeThermalLoadSpectrum.m](../scripts/reporting/extractBrakeThermalLoadSpectrum.m)）。
- 模块验证还会将报告写入 `tests/*/results/`，详见[测试导航](../tests/README.md)。
- 独立悬架的验证与导出位于 `suspension_geometry/results/`（运行时生成），见[悬架导航](../suspension_geometry/README.md)。

## 版本管理与记录

[.gitignore](../.gitignore)默认排除 `**/results/**` 生成物，仅放行 README 和占位文件。本机可见的结果文件未必包含在版本库中；不要在导航中逐次维护所有时间戳运行。

新增结果说明应记录代码版本、车辆参数、轮胎与赛道版本、运行配置、单位、导出来源和判定条件，并链接实际报告。结果字段和载荷谱导出约定需在对应分组就近补充。

时域闭环新结果中的 `provenance.json` 提供源码/模型与输入文件的内容哈希、Git
工作区状态及运行环境；MAT 中 `result.Meta.Provenance` 还保存实际生效的参数、配置
和场景。参数覆盖值由快照及其哈希记录，不能只根据当前字典或文件名解释历史结果。
轮胎配对验证结果位于 `tire/control_consistency/`，每组包含比较表、资格检查及两次
仿真的完整结果文件路径。
