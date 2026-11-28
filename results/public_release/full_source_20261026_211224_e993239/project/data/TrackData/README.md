# Autocross / Endurance 赛道来源与提取说明

新赛道的图片 / CSV 导入步骤、几何 MAT 格式、缓存规则，以及接入时域闭环、GUI、
准静态和参数扫描的具体修改位置，见 [赛道导入与仿真接入指南](../../trackdata/README.md)。
本目录保存原始赛道资料；项目根目录 `trackdata/` 保存仿真可复用的几何 MAT 文件。

## 当前数据链路

- 默认原图：`scenarios/Endurance/assets/2024_fsec_endurance_track.png`
- 官方出处：[2024 FSEC竞赛手册Handbook](https://img.sae-china.org/web/2024/10/2024FSEC%E7%AB%9E%E8%B5%9B%E6%89%8B%E5%86%8CHandbook.pdf)
- 原图 SHA-256：`C769CEBF8EAE4CAA92D0BE26629C7665D393E9EADDB17C0314140CC57E7A0531`
- 专用提取入口：`scripts/track/extractFsecEnduranceTrack.m`
- 通用图像提取器：`scripts/track/extractTrackFromImage.m`
- Endurance 场景入口：`scenarios/Endurance/createPathTrackingEnduranceScenario.m`
- Autocross 场景入口：`scenarios/Autocross/createPathTrackingAutocrossScenario.m`

Endurance 使用手册示意图提取的中心线。Autocross 为保持现有模型和回归工况的
共享路线合同，暂时复用同一几何，但元数据明确标记为仿真代理；它不是官方
Autocross 赛道图。

## 已替换的旧来源

旧实现优先读取本机 `data/TrackData/autocross_track_map.csv`，Endurance 再调用
Autocross 场景复用该 CSV。当时 CSV 被 `.gitignore` 排除，生成它的根目录
`track_map.png` 已不存在且从未进入 Git，因此旧几何的图像提取过程无法从仓库复现。
当前仓库保留旧 CSV 作为参考资料，新实现不再读取它；当前 `.gitignore` 不再排除
`data/` 和 `trackdata/`，新增赛道源数据和几何可随项目保存。

## 提取约定

- 图像 ROI：`[85, 165, 1140, 205]` 像素，格式为 `[x, y, width, height]`
- 起点：`[124, 278]` 像素
- 初始行驶方向：图像向下，随后统一校验为逆时针
- 灰度范围：`[90, 210] / 255`
- 色度容差：`15 / 255`
- 仅三个蓝旗超车区参与蓝色遮挡补全，排除 LAP 标牌和旗帜
- 红色虚线绕桩段由图中像素位置形成固定补充路径点并连续化
- 骨架化后删除所有端点支路，只保留单连通闭环
- 平滑距离：`8 m`
- 提取后对图中左上、左下、右上三个连接区域分别做局部高斯平顺化，并用
  二阶连续的 smootherstep 权重渐变回原中心线；终点前尖角使用同类处理，
  未标记的弯道不做额外全局平滑
- 起终点接缝前后 `16 m` 固定为 `X=0` 的竖直直线，出发方向沿 `-Y`，
  在 `42 m` 内渐变回原中心线
- 圈长：归一化为 `1000 m`
- 车道宽度：`3 m` 仿真假设；示意图没有提供可测量比例尺或连续边界宽度

由于来源是赛事说明示意图而非测绘图，提取结果适合 MIL/SIL 路径跟踪、能耗和
控制策略回归，不应作为真实赛场坐标或绝对圈速结论。

## FSG26 场地图中心线（2026）

源图为 `FSG26_map_v20260726_main.jpg`，SHA-256 为
`3C6F7C759CC3FC015EB00BFB5553E3F450CEA1F1CEE9EC06BBC578AC7FBC7120`。
运行 [`extractFsg26TrackCenterline.m`](../../scripts/track/extractFsg26TrackCenterline.m)
可重新生成本目录中的 `FSG26_centerline_pixels.csv`、
`FSG26_centerline_1000m.csv`、`FSG26_yield_lane_reference_pixels.csv`
和 `FSG26_centerline_preview.png`：

```matlab
projectRoot = pwd;
addpath(fullfile(projectRoot, "scripts", "track"));
[centerline, diagnostics, metricCenterline] = extractFsg26TrackCenterline();
disp(diagnostics.PassingZones);
```

像素 CSV 包含闭合赛道的一圈中心线，列为 `s_px,x_px,y_px`，X 向右、Y 向下。
起点位于地图中红色方块 7 左侧的赛道中心线，约为图像坐标 `(642,418)`；
保留源图提取的顺时针行驶点序。米制 CSV 的列为 `s_m,x_m,y_m`：
以该起点为 `(0,0)`，X 向右、Y 向上，
按修正后整圈像素弧长统一缩放，使**返回首点后的闭合长度恰为 1000 m**。
两份 CSV 都不重复首点，因此最后一行的 `s_m` 小于 1000 m。
该 1000 m 是仿真归一化假设，不是地图测绘所得的真实圈长。

预览图中洋红色是最终路线，橙色是让车车道的参考中心线，青色圆圈是
红色方块 7 附近的起点，黄色圆圈标出
绕桩区的四个橙色锥桶。Sling Shot、Kink、Wings、Pendulum 四处变宽路段
均按图中的颜色区分：**两排绿点限定超车车道，两排蓝点限定让车车道**。
提取器在普通路段使用灰色路面的中心线；在四处超车区沿两排绿点分别拟合
边界，以两条边界的中间位置生成最终路线，并用局部边界净距校正离散点引起
的偏差。蓝点车道只写入让车参考 CSV，不拼入最终闭合路线。
绿点路线与普通路段在两端各用约 30 像素的二阶连续权重衔接；绕桩路线交替
经过四个锥桶两侧。让车参考 CSV 的 `s_px` 是修正前骨架的采样站位，仅供
核对分道，不与最终中心线 CSV 的弧长逐行对应。该地图没有可核实的米制
比例尺或连续路宽，因此米制 CSV 仅是归一化几何。该路线已通过
[`createPathTrackingFSG2026Scenario.m`](../../scenarios/FSG2026/createPathTrackingFSG2026Scenario.m)
按 3 m 仿真全宽接入赛道列表，缓存为 `trackdata/fsg2026.mat`。
