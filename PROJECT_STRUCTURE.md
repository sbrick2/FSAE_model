# 项目结构

[返回文档入口](README.md)

本页依据 2026-11-28 的工作区目录及代码整理。目录树保留主要层次，不逐项列出 TTC 原始数据、缓存、时间戳结果或 MATLAB Project 元数据。

## 工程目录树

```text
FSAE_Simulation/
├── FSAE_Simulation.prj                # MATLAB Project 入口
├── README.md / PROJECT_STRUCTURE.md / GETTING_STARTED.md
├── LICENSE / NOTICE
├── .gitattributes / .gitignore        # 仓库文件与 Git LFS 大文件托管、生成物规则
├── apps/                             # 整车仿真与回放界面
│   ├── FSAESimulationApp.m
│   ├── FSAETireModelPanel.m
│   ├── FSAERaceReplayApp.m
│   ├── +fsaeApp/                     # 仿真中心模块化组件
│   └── +fsaeReplay/                   # Models / ViewModels / Views
├── data/                             # 参数字典及来源数据
│   ├── VehicleData.sldd
│   ├── AeroMaps/ / BatteryMaps/
│   ├── InverterMaps/ / MotorMaps/
│   ├── TireData/                      # TTC、松弛标定、清单及轮胎拟合数据
│   └── TrackData/                     # 赛道 CSV、图片及来源资料
├── models/                           # Simulink 模型层
│   ├── top/                          # 各类整车闭环顶层模型
│   ├── plant/                        # 7DOF / 10DOF 整车与 Plant 包装
│   ├── driver/                       # 驾驶员模型
│   ├── controller/                   # 车辆控制、力矩矢量和统一分配
│   ├── components/                   # 轮胎、气动、电池等部件
│   └── libraries/                    # 预留公共模型库
├── resources/project/                # MATLAB Project 文件、路径等元数据
├── results/                          # 仿真和分析生成物
│   ├── quasi_static/                 # GGV / lap_time / parameter_sweep
│   ├── time_domain_closed_loop/       # 按赛事及运行目录保存
│   ├── tire/
│   ├── motor_load_spectrum/
│   ├── brake_load_spectrum/
│   └── wheel_force_peaks/
├── scenarios/                        # 按赛事组织的场景构造函数
│   └── Acceleration/ / Autocross/ / Braking/ / DriverInputs/ / Endurance/ / FSG2026/ / Skidpad/
├── scripts/                          # 可复用 MATLAB 算法及基础设施
│   ├── initialization/               # 工程初始化、参数安装及模型构建
│   ├── track/ / tire/                # 赛道与轮胎处理
│   ├── ggv/ / lap_time/              # 稳态包络、速度剖面与圈速
│   ├── path_tracking/                # 路径跟踪和预测驾驶员算法
│   ├── torque_vectoring/ / unified_control/
│   ├── vehicle_10dof/                # 10DOF 悬架动力学函数
│   ├── simulation/                   # 配置、场景、模型选择及结果保存
│   └── reporting/ / replay/          # 分析导出与回放
├── simulation/                       # 面向运行的入口与绘图脚本
│   ├── quasi_static/
│   │   ├── simulation/
│   │   └── plotting/
│   ├── time_domain_closed_loop/
│   │   ├── simulation/
│   │   └── plotting/
│   └── tire/plotting/
├── suspension_geometry/              # 独立悬架几何工具及整车集成
│   ├── tests/
│   └── results/
├── tests/                            # 单元测试、验证脚本、总入口 runAllTests.m 与夹具
│   ├── battery/ / tire/ / path_tracking/
│   ├── quasi_static/                 # 含驾驶员、圈速及跨模型验证
│   ├── torque_vectoring/ / unified_control/
│   ├── vehicle_10dof/ / vehicle_dynamics/
│   └── helpers/
├── tools/                            # App 启动器及开发工具入口
├── trackdata/                        # 场景加载器生成或复用的赛道 MAT
└── cache/                            # MATLAB/Simulink 生成缓存（忽略）
```

## 各层的关系

| 层次 | 目录 | 职责与查阅入口 |
| --- | --- | --- |
| 工程启动 | [工程文件](FSAE_Simulation.prj)、[tools](tools/)、[initialization](scripts/initialization/) | 管理工程、启动界面、配置路径与字典；见[开始使用](GETTING_STARTED.md) |
| 交互界面 | [apps](apps/) | 提供参数、仿真、结果分析、悬架与回放界面 |
| 物理与控制模型 | [models](models/) | 组织顶层模型、整车、驾驶员、控制器及部件；见[模型索引](models/README.md) |
| 算法实现 | [scripts](scripts/) | 供模型、仿真脚本及 App 调用的公共函数 |
| 输入资料 | [data](data/)、[trackdata](trackdata/)、[scenarios](scenarios/) | 保存参数来源、赛道几何和场景构造；见[数据索引](data/README.md) |
| 仿真执行 | [simulation](simulation/) | 面向使用者的运行和绘图脚本；见[仿真索引](simulation/README.md) |
| 验证 | [tests](tests/)、[悬架测试](suspension_geometry/tests/) | 分层单测/集成测试（已纳入 Project 路径）与专项验证；见[测试索引](tests/README.md) |
| 运行输出 | [results](results/)、`cache/` | 结果、导出文件与缓存，不作为模型源代码 |

`simulation/` 集中用户运行入口，`scripts/simulation/` 提供其复用的配置、模型选择和结果处理函数。`data/TrackData/` 保存赛道来源资料，`trackdata/` 保存加载器使用的命名 MAT 几何文件。

## 入口调用概览

```text
tools/launchFSAESimulationApp.m
  └─ apps/FSAESimulationApp.m
       ├─ simulation/time_domain_closed_loop/simulation/runLapSimulation.m
       │    └─ scripts/simulation/ → scenarios/、models/ → results/
       └─ simulation/quasi_static/simulation/
            └─ scripts/ggv/、scripts/lap_time/ → results/quasi_static/

tools/launchFSAERaceReplay.m
  └─ apps/FSAERaceReplayApp.m
       └─ apps/+fsaeReplay/ 与 scripts/replay/
```

这里表示入口之间的职责关系；实际顶层模型由配置和模型选择函数确定，不能从文件名判断当前仿真采用哪条模型链。

## 结构检查发现

- `models/libraries/` 目前作为预留目录保留，暂不赋予业务职责。
- 已有测试覆盖范围应以实际测试文件为准，见[测试索引](tests/README.md)。
- 各模块的 `README.md` 就近维护，根目录 [README.md](README.md) 汇总导航；文档文件分布见总入口。
- [.gitignore](.gitignore) 默认忽略结果、缓存与本机配置，结果目录放行 `README.md` 和 `.gitkeep`；已有被跟踪文件仍以 Git 实际状态为准。
