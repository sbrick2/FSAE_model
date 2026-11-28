# 100 km/h 制动测试

在仿真中心的“时域闭环 → 赛事”选择 **制动测试 | 100 km/h → 静止**，然后开始仿真。可选择 7DOF 或 10DOF；场景使用 MF62 轮胎和专用制动驾驶员。

车辆从静止开始，给出四电机满驱动请求。实时纵向车速达到 100 km/h（27.7778 m/s）后，立即锁定制动阶段：电机目标转矩归零、液压制动请求为 100%，禁用再生制动，保留现有控制器的驱动限幅、牵引力控制和防抱死保护。车速降低后不会重新加速。

默认车速低于 0.05 m/s 且连续保持 0.5 s 才确认停车并结束仿真。1 km 直线用于容纳运动轨迹，不作为测试完成条件。达到仿真时间上限但未达到触发速度或未确认停车时，结果标为未完成。

脚本入口：

```matlab
addpath(fullfile(pwd, "scripts", "simulation"));
cfg = createLapSimulationConfig();
cfg.Track.Name = "braking";
cfg.Vehicle.DynamicsModel = "10DOF"; % 或 "7DOF"
cfg.Simulation.StopTime = 30;
cfg.Output.RunName = "braking_100kph";
FSAE_GUI_RUN_CONFIG = cfg;
run(fullfile(pwd, "simulation", "time_domain_closed_loop", ...
    "simulation", "runLapSimulation.m"));
```

结果保存在 `results/time_domain_closed_loop/braking/`，可在历史结果、分析绘图和赛事回放中加载。摘要显示加速时间、制动时间与制动距离。

| 结果字段 | 含义 |
| --- | --- |
| `Metrics.AccelerationTime` | 仿真开始至首次满制动请求的时间，s |
| `Metrics.BrakingTime` | 满制动请求开始至持续停车区间起点的时间，s |
| `Metrics.BrakingDistance` | 上述制动区间的实际累计运动距离，m |
| `Metrics.TotalTestTime` | 包含持续停车确认的完整测试时间，s |
| `Metrics.EventTiming.Metadata` | 制动起点车速、起止时间、停车阈值及确认时间 |

通用的 `Metrics.LapTime` 在此场景中与 `BrakingTime` 一致。速度和距离来自整车实际输出；停车保持期间的低速数值运动不计入制动距离。

`cfg.Braking.TargetSpeedKph`、`StandstillSpeed`（m/s）和 `StandstillHoldTime`（s）可用于调整脚本测试条件。重新生成独立模型时运行 `buildBrakingTestModels()`；已存在的模型文件不会被覆盖。
