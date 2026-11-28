# 时域闭环赛项仿真

本目录保存 7DOF/10DOF 时域闭环仿真和结果分析入口。

制动工况可在 GUI 选择“制动测试 | 100 km/h → 静止”，或设置 `cfg.Track.Name = "braking"`。车辆从静止满驱动加速，达到 100 km/h 后全力液压制动，确认停车后自动结束，并输出制动时间与距离。详见 [制动场景使用说明](../../scenarios/Braking/README.md)。

## 仿真入口

GUI 中的三个驾驶员按技术路线命名；脚本中的 `Driver.Model` 标识保持兼容。

| GUI 名称 | `Driver.Model` | 技术路线 |
|---|---|---|
| NMPC | `adaptive_autocross` | 全圈最短时间轨迹优化 + 在线双轨非线性模型预测控制，联合优化转向、四轮驱动转矩和统一液压制动 |
| LTV-MPC | `ltv_mpc` | GGV 速度规划 + 五状态线性时变模型预测控制，联合跟踪路径和速度 |
| Stanley-PI | `reference_speed` | GGV 速度规划 + 曲率前馈与 Stanley 横向反馈 + PI 速度控制 |

三个驾驶员均支持 7DOF/10DOF。详细说明见
[最短时间优化与 NMPC 驾驶员](../../docs/mechanical_driver_rebuild.md)和
[线性时变 MPC 驾驶员](../../models/driver/LTV_MPC_Driver.md)。

“时域闭环 → 仿真配置”提供再生制动、牵引力控制（TC）、扭矩矢量控制（TV）三个独立开关，对应脚本字段 `cfg.Driver.EnableRegen`、`EnableTC`、`EnableTV`，均使用 logical 标量，并随运行配置保存。NMPC 支持三项；LTV-MPC 和直线制动驾驶员支持再生制动、TC；Stanley-PI 支持再生制动、TV。当前驾驶员不支持的项会灰显，切换驾驶员会保留勾选偏好。

关闭再生制动后，预测和实际控制均禁止再生扭矩，制动使用固定比例的液压制动。开启时仍受电池 SOC 上限、充电功率、电机转矩和轮速限制。LTV-MPC 按再生优先、液压补足分配制动力；直线制动测试保持全液压制动，并在开启再生时叠加可用的电机制动。因此比较液压制动基线时，应关闭再生制动开关。

运行 `simulation/runLapSimulation.m`，在脚本顶部选择赛项、车辆自由度、驾驶员、轮胎模型、求解器档位和输出名称。结果默认写入：

```text
results/time_domain_closed_loop/<event>/
```

运行名称支持中文、空格、括号及其他合法文件名字符。保存目录时仅将 `<>:"/\|?*` 和控制字符替换为 `_`，去掉末尾的点和空格；原始名称仍保存在运行配置中。

输入配置、结果结构和验收要求见 [圈速仿真与结果分析规格](Lap_Simulation_Spec.md)。

`adaptive_autocross` 会根据赛道采样距离自动补足曲率检查窗口，保证相邻速度预瞄点之间没有漏检区间。例如采样距离 `0.1 m`、预瞄步长 `0.75 m` 时，曲率半窗口至少为 4 个采样点。实际窗口保存在结果配置的 `Driver.CurvatureFilterHalfWindow` 中；超过模型支持的 20 点半窗口时，会提示调整采样距离或预瞄步长。

## 绘图入口

`plotting/` 包含统一结果绘图和专项分析函数，入口配置、字段选择、四轮通道、单位与导出方式见 [绘图使用指南](plotting/README.md)。

## 相关文档

- [仿真入口总说明](../README.md)
- [结果信号参考](../Result_Signal_Reference.md)
- [自适应 Autocross 驾驶员](../../models/driver/Adaptive_Autocross_Driver.md)
- [TorqueVectoring 扭矩矢量](../../models/controller/Torque_Vectoring.md)
- [UnifiedControl 统一控制分配](../../models/controller/Unified_Control_Allocation.md)
