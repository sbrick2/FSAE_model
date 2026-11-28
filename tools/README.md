# 启动器与开发工具

[返回项目入口](../README.md) · [项目结构](../PROJECT_STRUCTURE.md)

`tools/` 保存 App 启动器和开发工具会话入口。界面实现位于 [apps/](../apps/README.md)，工程初始化函数位于 [scripts/initialization/](../scripts/initialization/)。

## 入口导航

| 文件 | 职责 | 调用关系 |
| --- | --- | --- |
| [launchFSAESimulationApp.m](launchFSAESimulationApp.m) | 启动整车仿真 App，可返回 App 对象 | 创建 [FSAESimulationApp](../apps/FSAESimulationApp.m) |
| [launchFSAERaceReplay.m](launchFSAERaceReplay.m) | 打开已保存结果或结果结构体；未传入结果时弹出 MAT 文件选择框 | 创建 [FSAERaceReplayApp](../apps/FSAERaceReplayApp.m) |
| [exportPublicRelease.ps1](exportPublicRelease.ps1) | 将当前工程脱敏复制导出至干净的公开仓库目录（排除 TTC、ESF、厂商手册及 `.git` 历史） | 同步刷新工程元数据并可选初始化 Git / 运行测试 |
| [startSATKSession.m](startSATKSession.m) | 启动 Simulink 代理工具会话并切换到项目目录 | 加载用户目录中的 toolkit 并调用 `satk_initialize` |

## App 启动示例

在 MATLAB 当前目录为项目根目录、工程已打开的情况下：

```matlab
addpath(fullfile(pwd, "tools"));
app = launchFSAESimulationApp();
```

回放启动器支持直接传入结果文件，也可交互选择：

```matlab
replayApp = launchFSAERaceReplay();
```

配置与结果格式见 [仿真导航](../simulation/README.md)。启动器当前位于本目录，详细参数以函数签名及 `arguments` 定义为准。

## 本机工具

`startSATKSession.m` 依赖用户目录下 `.matlab/agentic-toolkits/simulink` 的实际安装；本页未确认该工具在当前机器可运行。`tools/ffmpeg/` 是本机工具目录，受 [.gitignore](../.gitignore) 排除，视频编码选择实现见 [resolveRaceReplayEncoder.m](../scripts/replay/resolveRaceReplayEncoder.m)。

## 公开仓库导出

首次建仓时运行 [exportPublicRelease.ps1](exportPublicRelease.ps1) 生成干净目录并初始化 Git：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\exportPublicRelease.ps1 -Destination E:\FSAE_model_public -InitializeGit
```

后续向已存在的公开仓库同步更新时，改用 `-SyncExistingRepo` 保留 `.git` 历史并更新工作区文件，确认 `git status` 后正常提交推送：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\exportPublicRelease.ps1 -Destination E:\FSAE_model_public -SyncExistingRepo
```

可选参数包括 `-RunTests`（在导出目录跑一次快速单元测试）、`-ExcludeFittedTireData`（同时排除拟合后的 `TireModelData.mat` 与 `TireRelaxationData.mat`）和 `-IncludeTrackImages`。

本页仅整理工具职责与入口，未启动界面、工具会话或仿真。
