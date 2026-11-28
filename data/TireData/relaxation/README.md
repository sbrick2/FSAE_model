# MF62 轮胎松弛模型

新增 `models/components/TireMF62Relaxation.slx`，通过 `TireModel` 的模式 3
供 7DOF / 10DOF 时域仿真选择。四轮顺序为 `[FL FR RL RR]`，各轮独立，
共 8 个连续状态。原默认模式仍为稳态 MF62。

## 使用

GUI 的“轮胎模型”选择 `mf62_relaxation`，或在仿真配置中设置：

```matlab
cfg.Vehicle.TireModel = "mf62_relaxation";
```

直接使用模型时，可设置数据字典选择：

```matlab
selectTireProfile("Round9_43075_R20_Rim7",3,ConfirmVehicleSelection=true);
% 恢复稳态 MF62：
selectTireProfile("Round9_43075_R20_Rim7",1,ConfirmVehicleSelection=true);
```

重算与安装标定（不改变当前模式）：

```matlab
fitTireRelaxationData;
installTireRelaxationData;
runTireRelaxationVerification;
```

数值参数保存在数据字典 `TireRelaxation` 中，标定原始结果保存在
`TireRelaxationData.mat`。修改 `SigmaXM` / `SigmaYM` 可以做敏感性分析。
`buildTireModels` 保留已提交的松弛模型资产并重建包含模式 3 的选择接口。

## 状态方程

\[
\dot\kappa_e=\frac{v_r}{\sigma_x(F_z)}(\kappa-\kappa_e),\qquad
\dot\alpha_e=\frac{v_r}{\sigma_y(F_z)}(\alpha-\alpha_e).
\]

有效滑移送入现有 `TireMF62`。载荷、外倾角和路面参数实时传递，保持原有
联合滑移、利用率与摩擦圆限制；卸载和零附着时输出立即归零。
初始有效滑移为零，重新运行仿真时复位。载荷表线性插值，超出范围取端点。

第 7 个输入 `TransportSpeed` 为四轮速度，整车由
`WheelSlipKinematics.RegularizedSpeed` 接入，原信号为
`sqrt(VxWheel^2 + Tire.LowSpeedEpsilon.Value^2)`。模型再取速度绝对值并用
`MinimumSpeedMps = 0.1` 限制最小输运速度。停车数值正则化允许状态以有限速率
趋近输入；它不表示实测停车蠕变、静摩擦或驻车模型。

## 数据与参数

用户确认将 **43100 R20、7 英寸轮辋的数据作为 43075 等效数据**。
保留文件和 TireID 的原始来源。

| 载荷 N | 侧向 sigma_y / m | 纵向 sigma_x / m |
| ---: | ---: | ---: |
| 222.411 | 0.10694 | 0.08139 |
| 667.233 | 0.32890 | 0.38664 |
| 1112.055 | 0.51251 | 0.65562 |

精确值见 `relaxation_lengths.csv`。

- **侧向**：43075 的 Round 9 run 2。逐连续时间段识别转向后滚动事件，
  用速度积分得到距离，拟合归一化侧向力的指数建立过程。18 个 +/-1 度
  转出事件用于标定；35 个回零及 6 度事件留出验证。合并 10/12/14 psi，
  外倾角接近零。检查 0/10/20 ms 延迟敏感性，再按载荷汇总长度。
- **纵向**：不是直接辨识的纵向瞬态参数。先用 43100 run 30 估计侧向松弛长度，
  run 31 / 72 的小滑移区分别估计 Calpha / Ckappa，然后采用
  `sigma_x = sigma_y_43100 * Ckappa_43100 / Calpha_43100`。
  这引入了“纵向和侧向胎体平移刚度相等”的工程假设；参数为可调初值，
  `LongitudinalIsMeasured=false`，应做敏感性分析或用车辆试验进一步标定。

## 验证的含义

留出事件距离域响应形状的归一化 RMS 误差中位数约 **7.5%**，R2 中位数约
**0.944**。每个事件用自身实测初始/最终力归一化，因此该指标验证的是响应形状，
不是整套 MF62 对绝对力的预测误差，也不是最终模型在高速/联合滑移下的实测精度。
原始数据有时间缺口，拟合时不会跨缺口积分。拒绝数据不足、幅值过小或不合格事件。
本胎共提取 53 个完整响应事件；43100 对应结果也保留在审计表中。

`runTireRelaxationVerification` 直接仿真实际四轮模型：与一阶 ODE 解析解比较，
并检查稳态、诊断输出、反向速度、零速、卸载、路面摩擦限制、重复运行状态复位、
模式 3 选择和原 0/1/2 模式。测试不会永久改变模型参数或当前轮胎选择。

`tests/tire/TireRelaxationScalarHarness.slx` 为自动 Gherkin 测试提供标量接口，
将输入扩展到四轮后引用真实模型；`TireRelaxation.feature` 的 3 个场景、8 项断言
已通过。直接四轮验证与解析解的最大力误差约 0.00053 N。
7DOF / 10DOF 均以 `mf62_relaxation` 完成 1 秒加速场景闭环冒烟仿真。

GGV 和准静态参考速度规划继续计算该模型的稳态 MF62 极限；控制器预测模型也
沿用稳态近似。这里没有重新标定控制器。

## 回放与控制一致性比较

运行前将有效 `TireMFParameters` 和 `TireRelaxation` 固定到 SimulationInput，
并保存在 `result.Meta.Replay.Tire`。回放中的“稳态参考”表示该 MF62 参数下的
稳态容量；箭头和“记录”仍使用模型实际输出的瞬态轮胎力与利用率。
历史结果不会读取当前字典来补造缺失的轮胎参数。

结果中的 `Tire.SteadyStateFxWheel/FyWheel` 使用同一时刻记录的滑移率、侧偏角、
外倾角、载荷及路面输入，计算稳态 MF62 参考力。
`Tire.SteadyStateFxDifference/FyDifference` 和对应的四轮 RMS 指标用于量化
稳态预测近似与实际轮胎输出的差异，不是实测标定误差，也不单独作为失败条件。

```matlab
addpath(fullfile(pwd, 'tests', 'tire'));
report = runTireControlConsistencyVerification( ...
    Tracks="autocross", Drivers="ltv_mpc", DynamicsModels=["7DOF","10DOF"]);
```

每组先运行稳态 MF62，再以相同车辆、驾驶员、赛道、参考速度和求解设置运行松弛模式。
报告检查输入一致性、有效性、完赛和车辆包络，并列出圈时、跟踪误差、控制回退比例
及轮胎力差异。通过 `LengthScales=[0.5,1;1,1;2,1]` 可只扫描纵向松弛长度；
倍率只影响当次仿真，结果保存实际参数，不修改字典。
`RunFullEvents=false` 可运行短时检查，但不作为完整赛事验证。
