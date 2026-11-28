# 悬架几何 GUI 与整车模型导入

新硬点文件的表头、点名、单位、坐标方向及 CSV / Excel / MAT 示例，见
[新硬点文件的导入格式要求](README_HARDPOINT_FORMAT.md)。

整车仿真中心新增“悬架几何”模块，独立入口仍可使用。整车导入流程：

1. 启动 `launchFSAESimulationApp()`，进入“悬架几何”。
2. 默认载入 `E41硬点.xlsx`。分别选择 FL、RL，核对轮胎半径并填写静态外倾 / 前束；原表无轮轴，默认角度为 0°。
3. E41 只有左侧硬点。明确采用左右对称时，勾选“缺失右侧按左右对称镜像”；有独立四轮数据时直接读取四轮表。
4. 点击顶部的“保存四轮整车曲线包”得到 MAT 文件，或“当前曲线导入整车模型”直接应用。
5. 切换“时域闭环”，选择 10DOF，保留“启用已导入的悬架几何”并运行。取消勾选只对本次运行关闭，不删除已保存的曲线。

导入时备份 `data/VehicleData.sldd` 到 `cache/suspension_geometry/backups`，只写入 `Vehicle.SuspensionKinematics`。本次开发的自动验证使用字典副本和运行参数覆盖，没有把默认 0° 的 E41 曲线直接激活到真实车辆参数中。

10DOF 使用模型实际悬架压缩量（m），查询四轮外倾和前束，再叠加车身侧倾 / 俯仰的姿态变换。前束换成左转为正的车轮转角修正，叠加现有 Ackermann 转向，接入车辆动力学和轮胎模型。界面外倾仍以顶部向外为正；模型 `CamberAngle` 为统一 +Y 倾斜方向的轮胎倾角，镜像轮符号相反；结果另存 `Wheel.CamberOutward` 方便与 GUI 对照。

7DOF 没有垂向自由度，只使用轮跳 0 的静态角度。当前曲线为固定齿条下的一维轮跳运动学，不包含齿条行程与轮跳耦合、柔性 K&C 或轮距迁移对平面位置的反馈；弹簧、减振器和轮荷计算沿用原模型。

四轮只使用包含 0 的共同连续有效行程，越界取最近有效端点。时域结果保存 `Meta.SuspensionKinematics` 来源 / 镜像 / 初始角度 / 曲线快照，以及 `Wheel.SuspensionDeflection`、`Wheel.SuspensionLookupClamped` 和每轮越界采样数。有内部轮跳日志时优先使用实际模型信号；关闭日志时按圈速场景的恒定路面高度重建。

曲线包不能用单轮图表导出的 `*_analysis.mat` 替代。需要变量 `suspensionProfile`，轮序固定 FL、FR、RL、RR，运行数据单位 m / rad。也可以仅对一次脚本运行指定文件：

```matlab
cfg = createLapSimulationConfig();
cfg.Vehicle.DynamicsModel = "10DOF";
cfg.Vehicle.SuspensionKinematicsFile = "E:/FSAE_model_private/suspension_geometry/suspension_profile.mat";
FSAE_GUI_RUN_CONFIG = cfg;
run('E:/FSAE_model_private/simulation/time_domain_closed_loop/simulation/runLapSimulation.m');
```

模型中使用标准 1-D Lookup Table 和数学模块。正常使用无需 Agent Toolkit；维护脚本 `installSuspensionKinematicsModels` 仅在重建 Plant 后用原生 `model_edit` 恢复接线，避免重建覆盖此功能。

运行整车接口验证（短时路面激励，不代表完整圈速验证）：

```matlab
addpath('E:/FSAE_model_private/suspension_geometry/tests');
assertSuccess(runtests('TestSuspensionVehicleIntegration'));
report = runSuspensionVehicleVerification();
closed = runSuspensionClosedLoopVerification();
```

本次实测结果见 [整车集成验证记录](VALIDATION.md)，包括关闭功能的基线比较和真实闭环导入检查。

## 独立入口

打开并运行 `launchSuspensionGeometry.m` 即可启动，或在 MATLAB 命令窗口运行
（不需要初始化整车项目）：

```matlab
addpath('E:/FSAE_model_private/suspension_geometry');
app = suspensionGeometryGUI();
```

默认读取同目录下的 `E41硬点.xlsx`。没有该文件时才加载明确标注的
`example_hardpoints.csv`。也可以指定文件：

```matlab
app = suspensionGeometryGUI('E:/FSAE_model_private/suspension_geometry/E41硬点.xlsx');
```

## 使用

1. 选择 FL / FR / RL / RR；E41 原表包含左侧前、后悬，显示 FL、RL。
2. 在硬点表内编辑 X、Y、Z。点击行高亮该硬点，可以只显示某一组硬点。
3. 设置轮胎半径、轮跳范围、采样数，点击“更新运动学曲线”。默认轮跳范围为 −30～30 mm。
4. 拖动轮跳滑块预览已求解的姿态，前视图 / 侧视图 / 三维图同时显示并同步更新。
5. 点击“设为对比基准”，修改硬点并重新计算，可叠加比较同一车轮的曲线。
6. “保存硬点 CSV”保存所有已加载车轮；“导出曲线 / 图表”导出当前车轮的
   CSV、MAT 快照和 10 张 PNG 图（7 张曲线、3 张悬架视图）。文件名含车轮和时间，便于保留多次结果。

## 轮胎与轮辋显示

前视图、侧视图和三维视图使用半透明曲面显示已确认的轮胎 / 轮辋名义外形：

| 项目 | 规格 | 图中尺寸 |
| --- | --- | --- |
| 轮胎 | 16×7.5-10 | 外径 406.4 mm，名义宽度 190.5 mm |
| 轮辋 | 10×7J | 名义直径 254 mm，名义宽度 177.8 mm |
| 轮辋 ET | +37.1 mm | 安装参考面位于轮心外侧 37.1 mm |

`WheelCenter` 按轮胎 / 轮辋中心解释，`WheelAxisPoint` 定义外向轮轴。
ET 安装参考面沿该轴放置；正 ET 的方向依据
[ENKEI 的轮辋尺寸说明](https://www.enkei.co.jp/product/caution/size/)。
顶部显示尺寸；图中仅保留半透明轮辋安装参考面，不绘制 ET 尺寸线或文字。
“显示轮胎 / 轮辋”和“显示轮辋安装面”分别控制外形与安装面。
“显示轮轴辅助点”默认关闭，隐藏 `WheelAxisPoint` 和辅助轴线；
轮心及上下叉臂、横拉杆的实际硬点仍显示。隐藏辅助点不影响轮轴方向、轮跳或阿克曼计算。
曲面随轮跳、外倾和前束姿态一起更新，导出的视图也包含车轮外形。

轮胎半径默认 203.2 mm，可逐轮按实际半径修改；修改后需要更新曲线。
轮辋是名义胎圈座圆筒，未根据 J 标记重建具体轮缘轮廓，也未绘制未知的轮辐 / 轮毂细节。
轮胎断面为名义尺寸示意，不包含厂家实测断面或受载变形。
ET 用于显示安装面的相对位置，不将原始轮心硬点平移。
尺寸会随分析 MAT 和四轮曲线包一起保存。

## 阿克曼计算

“阿克曼”页根据左右前悬硬点扫描齿条位移，固定轮跳为 0，
同时约束上下叉臂、横拉杆长度与轮心高度。转角以左转为正，并扣除每个车轮的静态前束。
此计算使用硬点定义的实际连杆运动，图中的虚线用于比较理想阿克曼几何。

1. 读取左右前悬硬点；只有单侧时，明确采用左右对称后勾选顶部镜像选项。
2. 填写齿条行程下限、上限和采样数，默认 −40～+40 mm、41 点。
3. 齿条方向 XYZ 默认为 `[0, 1, 0]`，对应已确认的车辆横向 Y 轴。
   可修改为其它方向向量，程序会归一化后按所填位移移动左右横拉杆内点。
4. 核对轴距和前轮距。默认从硬点轮心推算；只有前悬数据时必须手动填写轴距。
   单侧前轮距默认按中心平面对称推算，计算时仍需显式勾选镜像。
5. 点击“计算阿克曼”，查看左右前轮转向增量、内外轮关系、几何阿克曼率和理想转角偏差。
6. “导出阿克曼曲线 / 图表”保存 CSV、MAT 及 4 张图。改变硬点或计算参数后需重新计算。

几何阿克曼率采用以下定义，其中 L 为轴距，T 为前轮距，
内轮 / 外轮按实际左转或右转识别，转角使用扣除静态前束后的幅值：

```text
Ackermann(%) = 100 × (L / T) × [cot(|δ外轮|) − cot(|δ内轮|)]
```

100% 对应理想纯滚动阿克曼，0% 对应平行转向，负值为反阿克曼。
理想几何关系参考 [MathWorks Kinematic Steering](https://www.mathworks.com/help/vdynblks/ref/kinematicsteering.html)。
直行、左右轮反向，以及任一轮转向增量不足 0.5° 时，不报告百分比，保留 `NaN`，
避免直行附近余切计算放大数值误差。不可达的齿条采样也保留缺口。

页底还报告旧系数转向模型的等效 `AckermannRate` 拟合值、0～1 限幅值和拟合 RMS 误差，供对比。
这个系数按页面的轴距 / 前轮距以及有效扫描范围拟合；
它与几何阿克曼百分比不是同一个量，单一系数不能精确重现所有连杆转向曲线。
如果曲线超出系数模型的 0～1 范围，页面会同时保留原始拟合值与限幅后误差。

保存曲线包或点击“当前曲线导入整车模型”会按当前硬点与参数计算阿克曼，
结果保存到 `suspensionProfile.Ackermann`，并自动接入整车转向。
7DOF、10DOF、驾驶员预测和轮速估计均使用计算出的左右前轮转向曲线。
现有输入仍为等效自行车转角（rad），按曲线中的 `EquivalentBicycle_deg` 转成查表坐标；
左右轮增量与悬架前束修正相加，静态前束只叠加一次。
`Ackermann.RuntimeTable` 各列为等效转角、FL、FR（rad）、齿条位移（m）和启用标志。
保留包含零齿条位置的连续有效分支，超出有效范围时取端点，不跨越不可达区域。
不单调或无法覆盖零点两侧的曲线会阻止导入。
重建模型后运行 `installSuspensionAckermannModels` 恢复转向接线；
`installSuspensionKinematicsModels` 也会自动执行该维护步骤。
关闭“启用已导入的悬架几何”会同时停用该转向曲线；
没有阿克曼结果的历史曲线包沿用 `Vehicle.AckermannRate` 转向。
准静态求解器在指定转向输入时也使用该曲线，零转向的 GGV 扫描保持原定义。

独立调用：

```matlab
data = readSuspensionHardpoints('E41硬点.xlsx');
ackermann = calculateSuspensionAckermann(data,(-40:2:40)', ...
    MirrorMissingCorners=true, RackDirection=[0 1 0]);
disp(ackermann.Curves);
disp(ackermann.ModelFit);
```

导出的阿克曼 CSV / MAT 属于计算结果，不是 `Point,X,Y,Z` 硬点文件。
MAT 保存 `ackermann` 和输入快照 `ackermannSnapshot`。

编辑后默认需要手动更新；启用“编辑后自动计算”可自动更新。旧曲线在修改后清空，
直到计算成功才允许导出。原始 Excel 不会被修改。

## E41 Excel 适配

支持现有表头 `悬架, 硬点, X / mm, Y / mm, Z / mm`，包括“前悬”“后悬”、
“上球头 / UCA 外点”“下球头 / LCA 外点”“束杆内点”“前束拉杆外点”等名称。

已确认 E41 原始坐标为 **X 向后、Y 向右、Z 向上，单位 mm**。
自动模式对这类中文表转换为 `X = -X原表, Y = -Y原表, Z = Z原表`；
界面和导出的 CSV 始终使用 **X 向前、Y 向左、Z 向上，单位 mm**。
只转换轴方向，不改变坐标原点。前、后轴由“悬架”列确定。

原表提供轮心，但没有轮轴方向和轮胎半径：

- 未提供 `WheelAxisPoint` 时，用“初始外倾”“初始前束”构造外向轮轴点，默认均为 0°。
- 轮胎按已确认的 16×7.5-10 设置初始半径 203.2 mm；若使用其它轮胎或实际半径不同，应修改。
- 手动修改 `WheelAxisPoint` 后，该车轮的角度输入停用，直接使用硬点定义的方向。
- 静态角度和半径会影响外倾、前束、动态主销偏距和机械拖距，硬点本身不能唯一确定它们。

## 通用导入格式

CSV / Excel 使用 `Point,X,Y,Z`，多车轮时增加 `Corner` 列，值为 FL、FR、RL、RR。
列名及标准英文点名不区分大小写，顺序任意。单车轮没有 Corner 时由轮心 X、Y
推测车轮名称；自定义坐标原点时建议显式提供 Corner。

| Point | 含义 |
| --- | --- |
| UpperWishboneFront | 上叉臂前内点 |
| UpperWishboneRear | 上叉臂后内点 |
| UpperWishboneOuter | 上球头 |
| LowerWishboneFront | 下叉臂前内点 |
| LowerWishboneRear | 下叉臂后内点 |
| LowerWishboneOuter | 下球头 |
| TieRodInner | 转向横拉杆 / 后悬前束杆内点 |
| TieRodOuter | 转向横拉杆 / 后悬前束杆外点 |
| WheelCenter | 轮心 |
| WheelAxisPoint | 轮轴上的外向点，可选；与轮心连线定义车轮轴方向 |

MAT 文件使用 `hardpoints` 变量，可为上述格式的 table，或以英文点名为字段、
坐标为三个数值的标量 struct；多车轮 struct 可以嵌套在 FL/FR/RL/RR 字段下。
struct 格式需要全部 10 点。分析快照也包含标准 hardpoints 表，可以再次导入；
重新导入时仍应核对轮胎半径，GUI 不自动恢复快照 settings。

“导入单位”“坐标方向”选择用于下一次读取；通用英文表自动模式默认为项目坐标，
中文 E41 表自动模式默认为已确认的 CAD 坐标。保存的 CSV 再导入应使用 mm 和
自动 / 项目坐标，不要再次选择 CAD 方向。

## 计算与符号

固定车架内点和横拉杆内点。上下叉臂保持刚性，立柱、横拉杆外点、轮心和轮轴点
作为一个刚体运动。求解五条连杆长度约束和轮心 Z 位移约束；内部使用 m，
用带解析雅可比的 Newton 迭代与小步续接，不依赖 Optimization Toolbox。
从静态位置分别向压缩、回弹方向求解，保留初始装配分支。

- 正轮跳：轮心向上，即压缩。
- 正外倾：轮胎顶部向车辆外侧倾斜，左右轮同义。
- 正前束：车轮朝内收；转向角（左转为正）等于 `-side * ToeIn`，左侧 side=1。
- 正主销后倾：上球头位于下球头后方。
- 正主销内倾：上球头位于下球头内侧。
- 轮心横向位移：每个车轮相对静态的向外位移，不是全轴轮距变化。
- 动态主销偏距：当前轮胎最低点相对同高度主销轴交点的向外距离。
- 机械拖距：同高度主销轴交点 X 减去轮胎最低点 X，交点在前为正。

轮胎最低点按圆形车轮平面计算；不包含轮胎变形、衬套柔性、车架侧倾、转向齿条行程、
碰撞、载荷或弹簧 / 减振器运动比。遇到几何奇异或不可达行程，不延拓到其它装配分支；
输出 `Valid=false`、数值 `NaN`，图上保留空缺。`ConstraintError_mm` 为最大几何约束误差。

独立调用求解器：

```matlab
data = readSuspensionHardpoints('E41硬点.xlsx');
result = solveSuspensionKinematics(data.Points{1},(-50:2:50)',203.2);
disp(result.Curves);
```

运行针对性验证：

```matlab
addpath('E:/FSAE_model_private/suspension_geometry/tests');
results = runtests('TestSuspensionGeometry');
assertSuccess(results);
```
