# 开始使用

[返回文档入口](README.md) · [查看项目结构](PROJECT_STRUCTURE.md)

本页说明现有工程入口，示例以 MATLAB 当前目录位于项目根目录为前提。本次仅检查文件及代码，未验证本机产品许可、完整工具箱依赖或运行结果。

## 打开工程

在 MATLAB 中打开 [FSAE_Simulation.prj](FSAE_Simulation.prj)，也可在项目根目录执行：

```matlab
project = openProject(pwd);
```

工程路径及文件注册信息存放在 [resources/project](resources/project/)。核心数据字典为 [data/VehicleData.sldd](data/VehicleData.sldd)。

如需显式执行初始化检查，可在已打开工程后执行：

```matlab
project = currentProject;
addpath(fullfile(project.RootFolder, "scripts", "initialization"));
project = initProject();
```

[initProject.m](scripts/initialization/initProject.m) 会打开或复用工程、设置进程隔离的 Simulink 缓存，并检查数据字典中的 Bus 定义。该检查不代表物理参数已完成标定。

[setupProject.m](scripts/initialization/setupProject.m) 用于创建或更新工程配置，会调整文件与路径注册并调用数据字典配置函数。需要重建工程配置时应先阅读其实现；日常打开工程按上述入口进行。

## 启动整车仿真 App

启动器当前位于 `tools/`。在已打开工程后执行：

```matlab
project = currentProject;
addpath(fullfile(project.RootFolder, "tools"));
app = launchFSAESimulationApp();
```

入口 [launchFSAESimulationApp.m](tools/launchFSAESimulationApp.m) 创建 [FSAESimulationApp](apps/FSAESimulationApp.m)。界面包含准静态、时域闭环、车辆参数、悬架几何和比赛回放相关功能；具体运行配置以界面和对应脚本为准。

## 定位仿真脚本

| 工作内容 | 用户入口 | 使用前需查看 |
| --- | --- | --- |
| 时域闭环圈速 | [runLapSimulation.m](simulation/time_domain_closed_loop/simulation/runLapSimulation.m) | 赛事、动力学模型、驾驶员、轮胎、控制开关和保存配置 |
| 当前参数 GGV | [plotCurrentGGV3D.m](simulation/quasi_static/simulation/plotCurrentGGV3D.m) | 参数字典、速度采样和轮胎配置 |
| 准静态圈速 | [runQuasiStaticLapTime.m](simulation/quasi_static/simulation/runQuasiStaticLapTime.m) | 可用的 GGV 文件和赛道配置 |
| 圈速参数扫描 | [runLapTimeParameterSweep.m](simulation/quasi_static/simulation/runLapTimeParameterSweep.m) | 参数组合、扫描范围与输出位置 |

这些文件是用户运行脚本，应先阅读脚本顶部的配置区，再按其说明执行。更多入口和结果目录见[仿真与结果](simulation/README.md)。

## 打开回放与悬架工具

调用回放启动器并选择已保存的 MAT 结果：

```matlab
project = currentProject;
addpath(fullfile(project.RootFolder, "tools"));
replayApp = launchFSAERaceReplay();
```

[launchFSAERaceReplay.m](tools/launchFSAERaceReplay.m) 也支持直接传入结果文件或结果结构体；参数以函数的 `arguments` 定义为准。悬架几何工具入口为 [launchSuspensionGeometry.m](suspension_geometry/launchSuspensionGeometry.m)，输入数据及整车集成入口见[数据与场景](data/README.md)。

## 环境基线与快速验证

- **已验证环境**：MATLAB / Simulink **R2026b (`26.2`)**，需安装 Simulink 与 Optimization Toolbox；并行参数扫描需 Parallel Computing Toolbox；回放后台 MP4 导出仅支持 Windows（并可搭配 FFmpeg 硬件编码）。
- 打开工程后，可执行统一测试入口做快速回归：

```matlab
results = runAllTests();              % 快速单元测试套件
results = runAllTests(Suite = "all"); % 包含 App / 回放 UI 测试
```
