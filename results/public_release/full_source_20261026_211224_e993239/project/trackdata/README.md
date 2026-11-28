# 赛道数据导入与仿真接入

本目录保存可复用的赛道几何 `trackdata/<赛道名>.mat`。导入新赛道需要先生成符合
PathTracking 接口的 `track`，再注册场景入口和界面选项，才能在仿真中选择。
当前程序使用固定赛道列表，不会扫描本目录自动添加选项。

`autocross` 赛道在界面和 `track.Name` 中命名为 `HeFei`；配置键和缓存文件
仍使用 `autocross` 和 `trackdata/autocross.mat`。
结果摘要中的赛道名称和参数扫描标题显示 `HeFei`，赛事名保留 `autocross`。

## 1. 目录用途与数据链路

| 位置 | 用途 |
| --- | --- |
| `trackdata/` | 仿真读取或生成的几何 MAT 文件；当前有 `acceleration`、`skidpad`、`autocross`、`endurance`、`fsg2026` |
| `data/TrackData/` | 原始图片、CSV 等输入资料，及[现有赛道来源说明](../data/TrackData/README.md) |
| `scenarios/<场景目录>/` | 场景生成函数，将几何、环境、初始状态和圈数组成 `scenario` |
| `scripts/track/` | 图片提取、中心线重采样、方向校验、几何缓存和模型 Bus 打包函数 |
| `scripts/simulation/createLapScenario.m` | 时域仿真的赛道选择入口 |
| `apps/FSAESimulationApp.m` | GUI 的赛道下拉框与配置生成 |

时域闭环的数据链路为：

```text
原始图片 / CSV / 参数化中心线
  -> 场景函数生成或加载 trackdata/<name>.mat
  -> scenario.Track + Environment + InitialState + NumberOfLaps
  -> 赛车线 / GGV 速度规划
  -> createLapSimulationInput
  -> makePathTrackingTrackData
  -> 顶层模型工作区 PathTrackingTrackData
  -> 7DOF / 10DOF 闭环仿真
```

新增几何通常复用现有 `.slx` 模型。赛道通过 `SimulationInput` 注入顶层模型工作区；
仅在 Base Workspace 中 `load` MAT 文件或修改同名变量，不能完成上述接入。

## 2. 几何格式与保存规则

`track` 是一个标量结构体，字段如下。其中坐标、航向、曲率、速度和半宽数组应为
相同长度的 `N×1 double`：

| 字段 | 单位 / 含义 |
| --- | --- |
| `Name` | 赛道标识字符串 |
| `IsClosed` | logical 标量；闭环为 `true`，开放路径为 `false` |
| `Length` | 单圈或完整开放路径长度，m |
| `SampleDistance` | 实际等弧长采样间隔，m，正有限数 |
| `X`、`Y` | 按行驶顺序排列的中心线坐标，m |
| `Heading` | 与坐标、行驶方向一致的航向角，rad |
| `Curvature` | 曲率，1/m；左弯为正 |
| `ReferenceSpeed` | 速度，m/s；规范圈速流程会用规划结果覆盖 |
| `LeftHalfWidth`、`RightHalfWidth` | 中心线到左右边界的距离，m，非负 |

建议同时记录 `SourceCsv` / `SourceImage`、`CoordinateConvention`、`WidthSource`
和提取参数，以便复现。图片坐标向下为正，转换到平面坐标时需处理 Y 轴方向。

采样约定：闭环输出不重复首点，`Length = N * SampleDistance`；开放路径包含首末点，
`Length = (N - 1) * SampleDistance`。原始坐标不能有连续重复点，需先重采样后计算
航向和曲率。当前 `makePathTrackingTrackData` 最多打包 262144 个采样点。
简单闭环可用 `orientPathTrackingClosedTrack(track, "counterclockwise")` 统一方向；
该函数保持首点，并在反转时交换左右半宽。开放路径和八字等自交路径应按赛事行驶顺序构造。

推荐通过 `loadOrCreatePathTrackingTrackData` 保存，而不是只保存坐标数组：

```matlab
[track, dataInfo] = loadOrCreatePathTrackingTrackData( ...
    "my_track", parameterSignature, buildFunction, ...
    UseSavedData = true, DataFolder = "");
track.TrackData = dataInfo;  % 场景中记录本次数据来源
```

MAT 文件内部保存 `track` 和 `metadata`，其中 `metadata` 包含：

- `Version = "path_tracking_track_data_v1"`。
- `TrackName`：缓存键，建议只使用小写字母、数字和下划线，例如 `fsg2026`。
- `ParameterSignature`：原始数据版本 / 校验值、采样间隔、宽度、提取参数等的签名。

`UseSavedData = true` 时，文件不存在或元数据不匹配会重新构建并替换同名文件；
匹配时直接加载。`false` 表示本次重新构建，既不读取缓存，也不写入缓存，
因此不能用它更新已有 MAT。需要更新已保存几何时，应改变签名并保持 `true`。
`DataFolder = ""` 指向项目根目录 `trackdata/`，指定其他目录时建议使用绝对路径。
缓存命中检查只核对结构和元数据，不替代几何质量检查。

## 3. 导入新赛道

以下命令均从项目根目录运行。先准备函数路径；运行模型前还需有效的车辆数据字典
`data/VehicleData.sldd`，并执行 `initProject()`。

```matlab
projectRoot = string(pwd);
addpath(fullfile(projectRoot, "scripts", "initialization"));
addpath(fullfile(projectRoot, "scripts", "track"));
addpath(fullfile(projectRoot, "scripts", "simulation"));
```

### 3.1 图片：通过已有赛事入口使用另一张图

对于浅色背景、单条深色闭合中心线且带红色起点标记的简单图片，可以直接使用
已有 Autocross / Endurance 入口。下例仍以 `autocross` 为赛事选项，但使用另一张图；
单独的缓存目录保留内置 `trackdata/autocross.mat`：

```matlab
cfg = createLapSimulationConfig();
cfg.Track.Name = "autocross";
cfg.Track.ImagePath = fullfile(projectRoot, "data", "TrackData", "my_track.png");
cfg.Track.SampleDistance = 0.5;
cfg.Track.UseSavedData = true;
cfg.Track.DataFolder = fullfile(projectRoot, "trackdata", "custom_image");
cfg.Simulation.StopTime = 180;

scenario = createLapScenario(cfg);  % 先检查提取几何
plot([scenario.Track.X; scenario.Track.X(1)], ...
     [scenario.Track.Y; scenario.Track.Y(1)]);
axis equal; grid on;

FSAE_GUI_RUN_CONFIG = cfg;  % 主脚本支持的完整配置注入入口
run(fullfile(projectRoot, "simulation", "time_domain_closed_loop", ...
    "simulation", "runLapSimulation.m"));
```

此入口固定将闭环归一化为 **1000 m、全宽 3 m、逆时针**，使用图片 SHA-256 和采样
间隔检查缓存。它未暴露 ROI、起点、实际圈长或宽度参数；现有 GUI 也没有图片选择控件。
场景说明仍沿用内置赛事的描述，因此正式接入独立赛道应使用下一节的专用场景函数。

### 3.2 图片：指定提取参数

带文字、图例、旗帜、彩色线或多条路线的图片，需要设置 ROI、阈值和起点。
例如仓库中的 `data/TrackData/FSG26_map_v20260726_main.jpg` 已有
[像素中心线与预览说明](../data/TrackData/README.md)，
并已按假设圈长导出 1000 m 归一化坐标。四处变宽路段按绿点超车车道
提取主路线，蓝点让车车道另存参考线；地图尚无可核实的米制比例尺和路宽。
本项目已将该结果注册为下文所述的 `FSG2026` 赛道；其他图片或 CSV 放入目录
不会自动得到可用的模型几何。
对于其他图片，使用
[`extractTrackFromImage.m`](../scripts/track/extractTrackFromImage.m) 逐项调整参数：

```matlab
imagePath = fullfile(projectRoot, "data", "TrackData", "my_track.png");
imshow(imread(imagePath));
[startX, startY] = ginput(1);  % 点击中心线上的起点，返回 [列, 行]

track = extractTrackFromImage(imagePath, ...
    SampleDistance = 0.5, ...
    TotalLength = 1000.0, ...
    LaneWidth = 3.0, ...
    SmoothingDistance = 8.0, ...
    StartPoint = [startX, startY], ...
    TravelDirection = "down", ...
    RegionOfInterest = [NaN, NaN, NaN, NaN], ...
    GrayIntensityRange = [0, 230], ...
    GrayChromaTolerance = 40, ...
    UseRedStartBridge = false, ...
    PruneSkeletonSpurs = true);
track = orientPathTrackingClosedTrack(track, "counterclockwise");
track.Name = "my_track";
```

图像提取需要 Image Processing Toolbox。上面的圈长、全宽和阈值是示例值，应按新图
和测量资料设置；无比例尺时，`TotalLength` 是归一化假设。ROI 格式为像素
`[x, y, width, height]`，全 NaN 表示全图。`TravelDirection` 的 `up` / `down` 指起点处
沿图像向上 / 向下追踪。蓝色遮挡可用 `IncludeBlueTrackAreas` 和 `BlueTrackRegions`
限定补全范围；局部断线可用 `SupplementalPathWaypoints` 补充。必须检查提取的是
完整路线，且平滑没有改变绕桩、发卡弯或起终点接缝。

将确认后的参数固定到场景的构建函数中，再通过第 2 节缓存入口保存。
图片 SHA-256、ROI、起点、圈长、宽度、平滑距离和阈值都应纳入 `ParameterSignature`。
`loadOrCreatePathTrackingImageTrack` 的通用分支只适合第 3.1 节的默认提取条件；
需要自定义这些参数时，直接包装 `extractTrackFromImage`。

### 3.3 CSV / 测绘坐标 / 参数化中心线

推荐准备 `data/TrackData/my_track_centerline.csv`，至少包含 `x_m,y_m` 两列，
单位为 m，行顺序为实际行驶顺序。第 4 节给出了读取该格式的完整场景模板。
`makePathTrackingParametricTrack` 会重采样并生成航向、曲率和固定全宽：

```matlab
points = readtable(fullfile(projectRoot, "data", "TrackData", ...
    "my_track_centerline.csv"));
x = double(points.x_m(:));
y = double(points.y_m(:));
% 闭环输入必须重复首点：该函数在 IsClosed=true 时会移除最后一个输入点。
if hypot(x(end) - x(1), y(end) - y(1)) > 1e-9
    x(end + 1, 1) = x(1);
    y(end + 1, 1) = y(1);
end
track = makePathTrackingParametricTrack(x, y, 0.5, 3.0, "my_track", true);
track = orientPathTrackingClosedTrack(track, "counterclockwise");
```

开放赛道使用 `IsClosed=false`，不追加首点。函数可能微调采样间隔以完整覆盖路线，
必须保留返回的实际 `track.SampleDistance`。参数化路线也可直接生成 `x,y` 后调用它。
此函数使用固定宽度，不会自动读取 CSV 中的边界列；需要变宽赛道时，按相同弧长网格
插值左右半宽，再写入 `LeftHalfWidth` / `RightHalfWidth`。

项目另有 `loadPathTrackingAutocrossCsv(csvPath, targetSpeed)`，要求完整列名：

```text
s_m,x_m,y_m,heading_rad,curvature_1pm,left_half_width_m,right_half_width_m
```

这个旧接口直接读入采样，按 `mean(diff(s_m))` 计算间隔，默认闭环并设置 Autocross
名称和旧来源说明，不会校验重采样质量。使用时需保证 `s_m` 从 0 等间隔递增，
首点不在末行重复，各列与方向一致，并更新名称、来源元数据。内置 Autocross / Endurance
目前使用图像提取链路，不会自动读取此 CSV。

### 3.4 已接入的 FSG2026 Autocross 赛道

`FSG2026` 已在时域闭环、准静态圈速和参数扫描的赛道列表中注册。
[`createPathTrackingFSG2026Scenario.m`](../scenarios/FSG2026/createPathTrackingFSG2026Scenario.m)
读取 `data/TrackData/FSG26_centerline_1000m.csv`，重采样为 PathTracking 几何，
并按 CSV 内容 SHA-256 缓存到 `trackdata/fsg2026.mat`。赛道起点位于原图红色方块 7
左侧的中心线；行驶顺序沿已确认的提取结果保持顺时针，不调用通用逆时针转换。
圈长 1000 m、全宽 3 m 都是仿真假设，其中 3 m 宽度不是地图测绘结果。

在 GUI 的赛道下拉框选择 `FSG2026` 即可。命令行时域入口使用：

```matlab
cfg = createLapSimulationConfig();
cfg.Track.Name = "fsg2026";
cfg.Track.SampleDistance = 0.5;
cfg.Simulation.StopTime = 180;
FSAE_GUI_RUN_CONFIG = cfg;
run(fullfile(projectRoot, "simulation", "time_domain_closed_loop", ...
    "simulation", "runLapSimulation.m"));
```

`scenario.Event` 保持为 `Autocross`，以沿用 Autocross 完赛线计时；赛道键、
结果目录和 MAT 文件名使用 `fsg2026`。准静态入口及参数扫描的 `eventName`
也接受 `fsg2026`。更改中心线 CSV 后，下次启用缓存的场景创建会根据 SHA-256
自动更新 MAT；单独修改原图时，须先重新运行中心线提取器生成 CSV。

## 4. 注册为可选择的独立赛道

以下以闭环单圈赛道 `my_track` 为例。代码块是**需要自行新增 / 修改的模板**；
这些入口目前尚未在程序中注册。赛道键、MAT 文件名、场景 `Event`、配置和下拉框值
统一使用 `my_track`，避免结果目录和回放匹配到另一条赛道。

### 4.1 新建场景函数

创建 `scenarios/MyTrack/createPathTrackingMyTrackScenario.m`。下面模板读取第 3.3 节
的 CSV，使用内容 SHA-256 检测源数据变化，保存到 `trackdata/my_track.mat`。
`my_track_v1` 是构建算法版本；改变算法时应更新它。

```matlab
function scenario = createPathTrackingMyTrackScenario(options)
arguments
    options.SampleDistance (1, 1) double {mustBePositive} = 0.5
    options.UseSavedData (1, 1) logical = true
    options.DataFolder (1, 1) string = ""
end
projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
addpath(fullfile(projectRoot, "scripts", "track"));
csvPath = fullfile(projectRoot, "data", "TrackData", "my_track_centerline.csv");
laneWidth = 3.0;  % 全宽，m；按实际资料修改
sourceHash = csvSHA256(csvPath);
signature = string(sprintf( ...
    "my_track_v1;csvSHA256=%s;sample=%.17g;width=%.17g;closed=1;direction=ccw", ...
    sourceHash, options.SampleDistance, laneWidth));
[track, dataInfo] = loadOrCreatePathTrackingTrackData( ...
    "my_track", signature, ...
    @() buildTrack(csvPath, options.SampleDistance, laneWidth), ...
    UseSavedData = options.UseSavedData, DataFolder = options.DataFolder);
track.TrackData = dataInfo;
track.ReferenceSpeed(:) = 0.0;  % 由规范圈速流程规划后再送入模型

environment = struct( ...
    "RoadGripScale", ones(4, 1), "RoadMuLimit", inf(4, 1), ...
    "RoadGrade", 0, "RoadBank", 0, "RoadHeight", zeros(4, 1), ...
    "AirDensity", 1.225, "WindVelocityGlobal", zeros(3, 1), ...
    "AmbientTemperature", 25, "Gravity", 9.80665, ...
    "EnableRoadDisturbance", false, "EnvironmentValid", true);
initialState = struct( ...
    "X", track.X(1), "Y", track.Y(1), "Psi", track.Heading(1), ...
    "Ux", 0.2, "Uy", 0, "YawRate", 0, "WheelSpeed", 0.8 * ones(4, 1));
scenario = struct( ...
    "ID", "PathTracking-MY-TRACK", "Event", "my_track", ...
    "Track", track, "Environment", environment, ...
    "InitialState", initialState, "StopTime", 180, "NumberOfLaps", 1, ...
    "EventDescription", "Imported custom closed track");
end

function track = buildTrack(csvPath, sampleDistance, laneWidth)
points = readtable(csvPath);
assert(all(ismember(["x_m", "y_m"], ...
    string(points.Properties.VariableNames))), "CSV 必须包含 x_m 和 y_m。");
x = double(points.x_m(:));
y = double(points.y_m(:));
assert(numel(x) >= 3 && all(isfinite([x; y])), "坐标必须有限且至少有三个点。");
assert(all(hypot(diff(x), diff(y)) > 1e-9), "删除连续重复坐标后再导入。");
if hypot(x(end) - x(1), y(end) - y(1)) > 1e-9
    x(end + 1, 1) = x(1);
    y(end + 1, 1) = y(1);
end
track = makePathTrackingParametricTrack( ...
    x, y, sampleDistance, laneWidth, "my_track", true);
track = orientPathTrackingClosedTrack(track, "counterclockwise");
track.SourceCsv = csvPath;
track.SourceImage = "";
track.WidthSource = "constant lane width supplied by custom scenario";
end

function digest = csvSHA256(filePath)
fileID = fopen(filePath, "rb");
assert(fileID >= 0, "无法读取赛道 CSV：%s", filePath);
cleanup = onCleanup(@() fclose(fileID));
bytes = fread(fileID, Inf, "*uint8");
messageDigest = java.security.MessageDigest.getInstance("SHA-256");
messageDigest.update(bytes);
rawDigest = typecast(messageDigest.digest(), "uint8");
digest = upper(string(reshape(dec2hex(rawDigest, 2).', 1, [])));
end
```

导入图片时，用第 3.2 节的固定提取调用替换 `buildTrack`，并相应修改源文件校验和
签名。环境、初始状态、圈数和缓存接口保持同一合同。需要多圈时，给场景函数增加
`NumberOfLaps` 参数，并在下面的选择分支传入 `cfg.Track.NumberOfLaps`。

### 4.2 注册时域脚本入口

在 [`createLapScenario.m`](../scripts/simulation/createLapScenario.m) 中修改三处：

1. 与其他场景目录一起添加 `addpath(fullfile(projectRoot, "scenarios", "MyTrack"), "-begin");`。
2. 在 `validateLapTrackConfig` 的 `validNames` 中加入 `"my_track"`，并更新无效赛道提示。
3. 在 `switch trackName` 中增加分支：

```matlab
case "my_track"
    scenario = createPathTrackingMyTrackScenario( ...
        SampleDistance = cfg.Track.SampleDistance, ...
        UseSavedData = useSavedData, DataFolder = dataFolder);
```

还需处理函数末尾现有的 `scenario.Track.SampleDistance = double(cfg.Track.SampleDistance)`。
参数化生成器返回的实际间隔可能与请求值略有差异，不能只改元数据。为新赛道保留
生成器的实际值，例如将该赋值改为：

```matlab
if trackName ~= "my_track"
    scenario.Track.SampleDistance = double(cfg.Track.SampleDistance);
end
```

新赛道不依赖默认 FSEC 图片，`cfg.Track.ImagePath` 保持 `""` 即可。修改
`runLapSimulation.m` 的赛道选项注释；通过参数选择区或下面的配置注入选择它：

```matlab
cfg = createLapSimulationConfig();
cfg.Track.Name = "my_track";
cfg.Track.SampleDistance = 0.5;
cfg.Track.NumberOfLaps = 1;
cfg.Track.ImagePath = "";
cfg.Track.UseSavedData = true;
cfg.Driver.Model = "reference_speed";  % 首次核对几何时使用
cfg.Vehicle.DynamicsModel = "7DOF";     % 也可选 "10DOF"
cfg.Simulation.StopTime = 180;         % 需覆盖整圈；有限值会覆盖场景默认值
FSAE_GUI_RUN_CONFIG = cfg;
run(fullfile(projectRoot, "simulation", "time_domain_closed_loop", ...
    "simulation", "runLapSimulation.m"));
```

规范入口会规划参考速度，再调用 `createLapSimulationInput`，不需要手动修改模型常量。
模板中的零参考速度只表示“几何尚未规划”，不能直接用该场景启动参考速度驾驶员。
`adaptive_autocross` 也通过同一赛道接口运行，需进一步检查赛车线、预瞄窗口和边界净空。

### 4.3 注册 GUI 选项

在 [`FSAESimulationApp.m`](../apps/FSAESimulationApp.m) 中，给时域闭环的
`app.EventDropDown` 的 `Items` 增加 `'my_track'`：

```matlab
"Items", {'acceleration', 'skidpad', 'autocross', 'endurance', 'my_track'}, ...
```

`buildRunConfig` 已将下拉框值写入 `cfg.Track.Name`，单圈模板无需增加转换逻辑。
若新赛道支持多圈，需要同时修改 `synchronizeConfiguration`：目前只有 `endurance`
启用圈数输入，其余选项会被重置为 1。关闭旧 App 实例，重新运行
`launchFSAESimulationApp()` 后，在“时域闭环”的赛道下拉框选择 `my_track`。

若新增目录需要在命令行直接调用，还应将 `scenarios/MyTrack` 加入项目搜索路径
（通过 MATLAB Project 管理路径，或维护 `setupProject.m` 的路径列表并刷新项目）。
注册目录中的 `.m` 和原始 CSV / 图片应随代码保存。

### 4.4 同时接入准静态与参数扫描

这些入口有独立的赛道列表，仅修改时域入口不会使它们同步支持新赛道：

| 入口 | 需要修改的位置 |
| --- | --- |
| 准静态单次圈速 | `simulation/quasi_static/simulation/runQuasiStaticLapTime.m` 的局部函数 `createEventScenario`；增加场景目录路径和新分支，返回场景、规范赛事名及 `FinalSpeed` 默认值 |
| 准静态圈速参数扫描 | `simulation/quasi_static/simulation/runLapTimeParameterSweep.m` 的局部函数 `createEventTrack`；增加路径和新分支，返回 `track`、速度规划选项及规范赛事名 |
| GUI 准静态单次圈速 | `app.QuasiEventDropDown.Items` |
| GUI 准静态参数扫描 | `app.QuasiSweepEventDropDown.Items` 和 `ItemsData`；显示名称和实际值保持对应 |

准静态分支应将规范赛事名设为 `my_track`，并沿用现有速度规划选项。
`calculateEventMetric` 对非 Skidpad 名称使用全程时间；若需要特殊赛事计时规则，
还需修改该函数及 `calculateLapSimulationEventMetric`。不要把自定义普通闭环标记为
`skidpad`，该计时合同要求专门的几何字段。

## 5. 接入后检查

先调用场景函数检查几何和缓存，再通过规范入口运行模型：

```matlab
addpath(fullfile(projectRoot, "scenarios", "MyTrack"));
first = createPathTrackingMyTrackScenario();
second = createPathTrackingMyTrackScenario();
assert(second.Track.TrackData.Loaded);  % 第二次应命中相同配置的缓存
track = second.Track;
fields = ["X", "Y", "Heading", "Curvature", ...
    "ReferenceSpeed", "LeftHalfWidth", "RightHalfWidth"];
n = numel(track.X);
for field = fields
    values = track.(field);
    assert(iscolumn(values) && numel(values) == n && all(isfinite(values)));
end
assert(track.Length > 0 && track.SampleDistance > 0);
assert(all(track.LeftHalfWidth >= 0) && all(track.RightHalfWidth >= 0));
assert(abs(track.Length - n * track.SampleDistance) < 1e-8 * track.Length);
packed = makePathTrackingTrackData(track);
assert(double(packed.SampleCount) == n);
plot([track.X; track.X(1)], [track.Y; track.Y(1)]);
axis equal; grid on;
```

上述长度检查适用于本页闭环模板。还应查看航向和曲率的接缝连续性、行驶方向、
宽度及初始姿态；对照原图 / 测绘点确认整条路线。完成第 4 节注册后，确认 GUI 可选，
`createLapScenario(cfg)` 返回正确赛道，规划速度有限，仿真能完成整圈，再按需切换
10DOF 或自适应驾驶员。图像归一化假设、宽度假设应在结果解释中保留。

回放的文件查找支持 `trackdata/<Config.Track.Name>.mat`，但要求文件中的
`metadata.TrackName` 与结果赛道名一致。搬移结果时保留对应 MAT 文件及源数据，
或在结果中记录可解析的 `Meta.TrackDataFile`，便于重新找到同一几何。

| 现象 | 排查位置 |
| --- | --- |
| MAT 已保存，但下拉框没有新赛道 | 检查 `EventDropDown.Items`，重新启动 App |
| 选择后提示 `InvalidTrack` | 检查 `createLapScenario` 的白名单与 `switch` 是否都增加了分支 |
| 提示找不到场景函数 | 检查场景目录路径、函数名与文件名 |
| 修改数据后仍加载旧几何 | 检查实际 `DataFolder`、源数据校验值与 `ParameterSignature` |
| 图片提取失败或提取到文字 / 图例 | 检查 ROI、灰度阈值、起点、断线补全与单闭环连通性 |
| 跟踪距离或终点错位 | 检查等弧长采样、实际 `SampleDistance`、重复首点和长度合同 |
| 有模型输出但车辆不前进 | 检查是否绕过规范入口，未规划 `ReferenceSpeed` |
| 准静态或扫描仍无法选择 | 分别检查第 4.4 节的脚本分支与 GUI 下拉框 |
