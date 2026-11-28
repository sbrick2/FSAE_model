# FSAE 整车仿真工程

本项目使用 MATLAB Project 和 Simulink 组织整车动力学、驾驶员与控制器模型，配套准静态圈速计算、整车仿真 App、结果回放和悬架几何工具。

文档随模块存放：根目录提供总入口和结构地图，各业务目录的 `README.md` 介绍本模块的职责、代码入口及关联文档。结构与审计同步日期：2026-11-28。

## 开始阅读

- [项目结构与调用关系](PROJECT_STRUCTURE.md)：查看目录树、各层职责及当前预留目录。
- [模型架构图](#模型架构图)：查看闭环信号、Plant 内部耦合及驾驶员与控制器分支。
- [开始使用](GETTING_STARTED.md)：打开 MATLAB Project、启动 App、定位仿真脚本。
- 工程文件：[FSAE_Simulation.prj](FSAE_Simulation.prj)。

## 模块文档目录

| 文档入口 | 内容 |
| --- | --- |
| [apps/README.md](apps/README.md) | 整车仿真、参数和结果界面，以及回放界面分层 |
| [models/README.md](models/README.md) | 顶层模型、7DOF / 10DOF、驾驶员、控制器与部件 |
| [scripts/README.md](scripts/README.md) | 初始化、轮胎、赛道、路径跟踪、控制和结果处理函数 |
| [data/README.md](data/README.md) | 参数字典、来源数据、轮胎及部件数据 |
| [trackdata/README.md](trackdata/README.md) | 赛道 MAT 文件、加载与重建入口 |
| [scenarios/README.md](scenarios/README.md) | 各比赛项目的场景构造入口 |
| [simulation/README.md](simulation/README.md) | 仿真流程、结果保存、分析与回放 |
| [simulation/quasi_static/README.md](simulation/quasi_static/README.md) | GGV、准静态圈速与参数扫描 |
| [simulation/time_domain_closed_loop/README.md](simulation/time_domain_closed_loop/README.md) | 时域闭环运行、绘图与结果 |
| [suspension_geometry/README.md](suspension_geometry/README.md) | 硬点、悬架运动学、整车集成与专项验证 |
| [tests/README.md](tests/README.md) | 单元测试、验证脚本与已有测试模块 |
| [results/README.md](results/README.md) | 输出目录、运行文件和版本管理约定 |
| [tools/README.md](tools/README.md) | App 启动器和开发工具 |

```text
FSAE_Simulation/
├── README.md                         # 总导航
├── PROJECT_STRUCTURE.md              # 工程结构地图
├── GETTING_STARTED.md                # 工程与 App 入口
├── apps/README.md
├── models/README.md
├── scripts/README.md
├── data/README.md
├── trackdata/README.md
├── scenarios/README.md
├── simulation/
│   ├── README.md
│   ├── quasi_static/README.md
│   └── time_domain_closed_loop/README.md
├── suspension_geometry/README.md
├── tests/README.md
├── results/README.md
└── tools/README.md
```

## 常用代码入口

| 任务 | 入口 |
| --- | --- |
| 启动整车仿真界面 | [launchFSAESimulationApp.m](tools/launchFSAESimulationApp.m) |
| 时域闭环圈速 | [runLapSimulation.m](simulation/time_domain_closed_loop/simulation/runLapSimulation.m) |
| 准静态计算 | [准静态运行脚本](simulation/quasi_static/simulation/) |
| 查询与更新车辆参数 | [listVehicleParameters.m](scripts/initialization/listVehicleParameters.m)、[updateVehicleParameters.m](scripts/initialization/updateVehicleParameters.m) |
| 打开回放 | [launchFSAERaceReplay.m](tools/launchFSAERaceReplay.m) |
| 打开悬架几何工具 | [launchSuspensionGeometry.m](suspension_geometry/launchSuspensionGeometry.m) |

## 模型架构图

以下架构依据 2026-11-03 的模型引用、SLX 连线和算法源码静态核对，未运行仿真或测试。图中合并了选择器、Mux 和单位换算，保留主要模型、信号及反馈关系。

### 整车闭环总图

本图以自适应驾驶员顶层模型为例；其他驾驶员与控制器的配套关系见下方分支图。

```mermaid
flowchart TB
    TRACK["赛道数据<br/>中心线、曲率、边界、参考轨迹"]
    ENV["EnvironmentBus<br/>附着、路面高度、风速、空气密度"]

    subgraph LOOP["顶层闭环模型"]
        D["驾驶员模型<br/>路径与速度决策"]
        C["车辆控制器<br/>轮端分配与执行器约束"]
        P["整车 Plant<br/>VehiclePlant / VehiclePlant10DOF"]
        S["PathTrackingSensorModel<br/>车辆状态 → 测量信号"]
        SM["SensorFeedbackMemory"]
        PM["PowertrainFeedbackMemory"]
        REF["TrackReferenceCore<br/>当前位置对应的赛道参考"]
    end

    TRACK -->|"PathTrackingTrackDataBus"| D
    TRACK --> REF
    ENV --> P

    D -->|"MechanicalDriverCommandBus"| C
    C -->|"ActuatorCommandBus<br/>转向、四轮电机扭矩、摩擦制动"| P

    P -->|"VehicleStateBus<br/>位置、速度、姿态、轮胎状态"| S
    P -->|"PowertrainStateBus"| S
    P -->|"电机转速、实际扭矩、SOC 等"| PM

    S -->|"SensorBus"| SM
    SM --> D
    SM --> C
    SM --> REF
    PM --> D
    PM --> C

    REF --> R["TrackReferenceBus<br/>局部参考与诊断输出"]
    D --> DD["MechanicalDriverDebugBus"]
    C --> CD["ControllerDebugBus"]
```

两条反馈路径分别传递传感器测量和动力总成状态。自适应、LTV MPC 和制动分支使用扩展的 `MechanicalDriverCommandBus`；参考速度及统一控制分支使用 `DriverCommandBus`。各分支最终输出统一的 `ActuatorCommandBus`。

对应模型：[FSAE_AdaptiveAutocross_7DOF.slx](models/top/FSAE_AdaptiveAutocross_7DOF.slx)、[FSAE_AdaptiveAutocross_10DOF.slx](models/top/FSAE_AdaptiveAutocross_10DOF.slx)。接口定义见 [createProjectFoundationDataDictionary.m](scripts/initialization/createProjectFoundationDataDictionary.m) 和 [createMechanicalDriverBusDefinitions.m](scripts/initialization/createMechanicalDriverBusDefinitions.m)。

### 整车 Plant 内部耦合

本图展开动力、制动、轮胎、车身和悬架之间的连接。标注“仅 7DOF”或“仅 10DOF”的连线随所选模型使用，其他指向 `SuspensionDynamics` 的虚线也仅用于 10DOF。

```mermaid
flowchart TB
    CMD["ActuatorCommandBus"]
    ENV["EnvironmentBus"]

    subgraph ENERGY["动力与制动"]
        PT["PowertrainModel<br/>电机限扭、限速、传动"]
        BAT["BatteryPackModel<br/>功率限制、电压、电流、SOC"]
        MEM["PowerScaleMemory<br/>含起步功率处理"]
        BRAKE["摩擦制动处理<br/>总需求 → 固定制动力分配<br/>旋转方向与使能处理"]
        NET["轮端净扭矩<br/>驱动扭矩 − 摩擦制动扭矩"]

        PT -->|"未限功率的电功率需求"| BAT
        BAT -->|"允许功率比例"| MEM
        MEM -->|"驱动 / 回收功率缩放"| PT
        PT -->|"传动后轮端扭矩"| NET
        BRAKE --> NET
    end

    subgraph CONTACT["转向与轮胎接触"]
        STEER["SteeringGeometry<br/>转向几何 / Ackermann"]
        KC["SuspensionKinematics<br/>外倾角与附加转向修正"]
        DELTA["四轮实际转向角"]
        SLIP["WheelSlipKinematics<br/>滑移率 κ、侧偏角 α<br/>低速正则化"]
        TIRE["TireModel：四选一<br/>TireSimple / TireMF62 / TireTTCMap / TireMF62Relaxation"]
        LOAD7["LoadTransferModel<br/>7DOF 轮载分配"]

        STEER --> DELTA
        KC -->|"附加转向角"| DELTA
        KC -->|"外倾角 γ"| TIRE
        SLIP -->|"κ、α"| TIRE
        LOAD7 -.->|"仅 7DOF：四轮 Fz"| TIRE
    end

    subgraph CORE["动力学核心：Vehicle7DOF / Vehicle10DOF"]
        FORCE["ForceCoordinateTransform<br/>轮胎坐标 → 车身坐标"]
        BODY["BodyDynamics：3DOF<br/>纵向 Ux、横向 Uy、横摆 r"]
        WHEEL["WheelDynamics：4DOF<br/>四轮旋转速度 ω"]
        CENTER["WheelCenterKinematics<br/>各轮接地点纵 / 横向速度"]
        POSE["PoseKinematics<br/>全局 X、Y、航向 Ψ"]
        SUSP["SuspensionDynamics：仅 10DOF<br/>垂向、侧倾、俯仰<br/>弹簧、阻尼、防倾杆"]

        FORCE -->|"合力与横摆力矩"| BODY
        BODY --> POSE
        BODY --> CENTER
        BODY -.->|"Ax、Ay"| SUSP
    end

    AERO["AeroModel<br/>气动力、前 / 后下压力"]

    CMD -->|"四轮电机扭矩请求"| PT
    CMD -->|"摩擦制动请求"| BRAKE
    CMD -->|"转向请求"| STEER

    NET --> WHEEL
    TIRE -->|"轮胎纵向力 Fx"| WHEEL
    TIRE -->|"四轮 Fx、Fy"| FORCE

    DELTA --> FORCE
    DELTA --> CENTER
    WHEEL -->|"ω"| SLIP
    WHEEL -->|"ω"| PT
    WHEEL -->|"旋转方向"| BRAKE
    CENTER -->|"接地点速度"| SLIP

    BODY -->|"Ax、Ay"| LOAD7
    BODY -->|"Ux、Uy"| AERO
    AERO -->|"气动力"| BODY
    AERO -->|"前 / 后下压力"| LOAD7
    AERO -.->|"前 / 后下压力"| SUSP

    SUSP -.->|"仅 10DOF：四轮 Fz"| TIRE
    SUSP -.->|"仅 10DOF：行程、侧倾、俯仰"| KC

    ENV -->|"附着缩放与摩擦上限"| TIRE
    ENV -->|"风速、空气密度"| AERO
    ENV -.->|"路面高度及其变化率"| SUSP
```

| 内容 | 7DOF | 10DOF |
| --- | --- | --- |
| 基础运动 | 车身平面 3DOF + 四轮旋转 4DOF | 同左 |
| 额外车身运动 | — | 垂向、侧倾、俯仰 3DOF |
| 轮胎法向载荷来源 | `LoadTransferModel` | `SuspensionDynamics` |
| 悬架几何输入 | 没有动态悬架行程反馈 | 动态行程、侧倾、俯仰 |
| 姿态输出 | 侧倾、俯仰等使用零值占位 | 动态求解 |

`VehiclePlant10DOF` 的四轮垂向载荷直接来自 `SuspensionDynamics`（已移除原冗余的 `LoadTransferModel` 块）。10DOF 核心的外倾角占位输出也未接入轮胎；轮胎外倾角来自 `SuspensionKinematics`。

四轮向量顺序统一为 `[FL, FR, RL, RR]`。位置与行程使用 m，速度使用 m/s，角度使用 rad，力使用 N，扭矩使用 N·m。

对应模型：[VehiclePlant.slx](models/plant/VehiclePlant.slx)、[VehiclePlant10DOF.slx](models/plant/VehiclePlant10DOF.slx)、[Vehicle7DOF.slx](models/plant/Vehicle7DOF.slx)、[Vehicle10DOF.slx](models/plant/Vehicle10DOF.slx)。悬架动力学实现见 [vehicle10DOFSuspensionDynamics.m](scripts/vehicle_10dof/vehicle10DOFSuspensionDynamics.m)。

### 驾驶员与控制器分支

下图中的分支由不同顶层模型选择，运行时使用其中一组。全局最短时间规划在闭环仿真前执行，其结果供自适应驾驶员在线跟踪和优化。

```mermaid
flowchart TB
    TRACK["赛道、参考轨迹与目标速度"]
    FB["反馈输入<br/>SensorBus + PowertrainStateBus"]

    subgraph MPC["自适应 / 预测驾驶分支"]
        PLAN["全局最短时间规划<br/>联合优化路径、速度、执行器"]
        NMPC["AdaptiveAutocrossDriver<br/>MechanicalActuatorPredictiveDriver<br/>在线非线性 MPC"]
        PRED["内部预测模型<br/>双轨车辆、轮胎、悬架<br/>电机、转向与电池约束"]
        LTV["LTVMPCPathTrackingDriver<br/>低阶线性时变 MPC"]
        STOP["BrakingTestDriverModel<br/>目标车速触发全力制动"]

        EST["接触状态估计<br/>轮载、侧偏角、轮胎力容量"]
        ALLOC["MechanicalControlVehicleController<br/>执行器目标约束 / 轮端力分配"]
        PROTECT["滑移保护与使能<br/>TC、ABS、回收及扭矩变化约束"]

        PLAN -->|"全局轨迹与控制参考"| NMPC
        PRED -.->|"预测与约束评估"| NMPC
        NMPC -->|"转向、四轮扭矩、液压制动比例"| ALLOC
        LTV -->|"转向与纵向执行器请求"| ALLOC
        STOP -->|"加速 / 制动请求"| ALLOC
        EST -->|"可用轮胎力容量"| ALLOC
        ALLOC --> PROTECT
    end

    subgraph TV["参考速度 / 扭矩矢量分支"]
        DRIVER["PathTrackingDriver<br/>路径跟踪与速度控制"]
        YAW["YawController<br/>目标横摆率 + PI 反馈"]
        TVA["TorqueVectoringAllocator<br/>纵向总需求 + 差动扭矩<br/>电机 / 功率限幅、制动混合"]

        DRIVER -->|"转向、纵向加速度请求"| TVA
        DRIVER -->|"转向请求"| YAW
        YAW -->|"目标横摆力矩"| TVA
    end

    subgraph UC["统一控制专用分支"]
        UDRIVER["UnifiedControlPathTrackingDriver<br/>复用路径跟踪驾驶员"]
        UYAW["YawController"]
        UEST["轮端约束估计<br/>轮载、附着余量、滑移状态"]
        UA["TorqueAllocator<br/>纵向力 / 横摆力矩联合分配<br/>驱动、回收、摩擦制动混合"]

        UDRIVER -->|"纵向需求"| UA
        UDRIVER -->|"转向请求"| UYAW
        UYAW -->|"目标横摆力矩"| UA
        UEST --> UA
    end

    TRACK --> PLAN
    TRACK --> NMPC
    TRACK --> LTV
    TRACK --> DRIVER
    TRACK --> UDRIVER

    FB --> NMPC
    FB --> LTV
    FB --> STOP
    FB --> EST
    FB --> ALLOC
    FB --> DRIVER
    FB --> YAW
    FB --> TVA
    FB --> UDRIVER
    FB --> UYAW
    FB --> UEST
    FB --> UA

    PROTECT --> OUT["统一输出：ActuatorCommandBus"]
    TVA --> OUT
    UA --> OUT
    OUT --> PLANT["整车 Plant"]
```

自适应分支的横摆和轮端扭矩决策已进入联合优化，配套的机械控制器负责执行约束与滑移保护；独立的 `YawController` 用在扭矩矢量和统一控制分支。控制侧的轮载与轮胎容量通过测量反馈估计，与 Plant 的轮胎力、轮载真值输出分开。

| 配置或专用分支 | 驾驶员模型 | 配套控制器 |
| --- | --- | --- |
| `adaptive_autocross` | `AdaptiveAutocrossDriver` | `MechanicalControlVehicleController` |
| `ltv_mpc` | `LTVMPCPathTrackingDriver` | `MechanicalControlVehicleController` |
| `braking` 赛事 | `BrakingTestDriverModel` | `MechanicalControlVehicleController` |
| `reference_speed` | `TorqueVectoringPathTrackingDriver`，内部引用 `PathTrackingDriver` | `TorqueVectoringVehicleController` |
| 统一控制专用模型 | `UnifiedControlPathTrackingDriver`，内部引用 `PathTrackingDriver` | `UnifiedControlVehicleController` |

常规圈速分支由 [resolveLapModelSelection.m](scripts/simulation/resolveLapModelSelection.m) 选择。统一控制分支使用专用顶层模型 [FSAE_UnifiedControl_ClosedLoop.slx](models/top/FSAE_UnifiedControl_ClosedLoop.slx)，不作为该选择函数中的独立驾驶员选项。

主要实现：[全局规划准备](scripts/simulation/prepareMechanicalDriverScenario.m)、[非线性预测驾驶员](scripts/path_tracking/MechanicalActuatorPredictiveDriver.m)、[在线 NMPC](scripts/path_tracking/mechanicalDriverActuatorNMPC.m)、[机械控制器](scripts/unified_control/MechanicalVehicleController.m)、[扭矩矢量控制器](models/controller/TorqueVectoringVehicleController.slx)、[统一控制模型](models/controller/UnifiedControlVehicleController.slx)。其他模型与算法入口见 [models/README.md](models/README.md)。

## 文档维护约定

1. 新增说明放在对应模块内，并更新该模块的 `README.md`；跨模块入口再加入本页。
2. 模型坐标系、信号与算法说明归入 `models/`；参数来源、单位和导入格式归入 `data/`；仿真配置、结果格式归入 `simulation/`；验证判据与基准归入 `tests/`。
3. 使用相对链接指向真实文件，移动代码时同步更新文档；不逐项列出缓存或时间戳结果。
4. 区分代码已有功能、待补充内容和实际运行结论。记录验证结论时附上环境、配置、日期及结果依据。

## 环境与运行基线

- **已验证版本**：MATLAB / Simulink **R2026b (`26.2`)**（当前 `.slx` 模型均以 R2026b 格式保存）。
- **必需工具箱**：Simulink、Optimization Toolbox（用于 GGV LP 与机械驾驶员 QP/SQP 规划）。
- **可选依赖**：Parallel Computing Toolbox（并行参数扫描）、MATLAB Coder / Simulink Coder（部分机械驾驶员编译测试）、Windows + FFmpeg（回放后台 MP4 硬件编码导出）。
- **统一测试入口**：打开工程后运行 `tests/runAllTests.m`，支持 `Suite = "fast"`（默认，46 个快速单测）、`"ui"`（2 个 App 与回放界面测试）、`"integration"`（6 个闭环与重负载集成测试）和 `"all"`。

## 开源协议与数据声明

- **代码与模型协议**：本仓库原创 MATLAB 代码、Simulink 模型结构、App 界面及文档基于 [Apache License 2.0](LICENSE) 开源，版权及附加说明见 [NOTICE](NOTICE)。
- **第三方与车队数据**：公开版本不包含 FSAE TTC 原始轮胎试验数据、厂商受版权保护的数据表/特性包以及特定车队的实车申报资料；内置基准参数与示例硬点仅用于软件链路验证与功能演示，不代表实车标定结果。
- **使用自有 TTC 数据**：若使用者自行通过 FSAE TTC 获取试验数据并在本地生成轮胎数据库后对外发表或展示结果，请按 TTC 规范致谢 Calspan 与 FSAE TTC。
