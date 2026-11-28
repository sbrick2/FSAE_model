function [axesHandles, plotInfo] = renderRacecarComparisonTabs( ...
        tabGroup, resultA, resultB, resultType, plotFormat, xParameter, parameter, labels)
%RENDERRACECARCOMPARISONTABS 绘制双结果、公共范围差值和指标对比。
arguments
    tabGroup (1, 1)
    resultA (1, 1) struct
    resultB (1, 1) struct
    resultType (1, 1) string
    plotFormat (1, 1) string
    xParameter (1, 1) string
    parameter (1, 1) string
    labels (1, 2) string
end
% 赛道差值按累计距离配对，避免将不同采样率的轨迹按行相减。
if plotFormat == "track"
    if resultType == "time_domain"
        xParameter = "Distance";
        if isfield(resultA, "Track") && isfield(resultB, "Track") && ...
                isfield(resultA.Track, "EventDistance") && isfield(resultB.Track, "EventDistance")
            xParameter = "Track.EventDistance";
        end
    else
        xParameter = "SpeedProfile.ProgressS";
    end
end
c = compareRacecarAnalysisResults(resultA, resultB, resultType, xParameter, parameter);
delete(tabGroup.Children);
if plotFormat == "line"
    ax = newAxesTab(tabGroup, "A/B 叠加");
    hold(ax, "on");
    drawLines(ax, c.XA, c.DataA, c.Info.ChannelNames, "A", "-");
    drawLines(ax, c.XB, c.DataB, c.Info.ChannelNames, "B", "--");
    hold(ax, "off");
    legend(ax, "Location", "best", "Interpreter", "none");
    xlabel(ax, axisLabel(c.XInfo)); ylabel(ax, axisLabel(c.Info));
    title(ax, c.Info.DisplayName + "：A 实线 / B 虚线");
    deltaAxes = newAxesTab(tabGroup, "差值 B−A");
    hold(deltaAxes, "on");
    drawLines(deltaAxes, c.CommonX, c.Difference, c.Info.ChannelNames, "B−A", "-");
    hold(deltaAxes, "off");
    xlabel(deltaAxes, axisLabel(c.XInfo)); ylabel(deltaAxes, "B−A：" + axisLabel(c.Info));
    title(deltaAxes, "公共范围差值（B−A）");
    yline(deltaAxes, 0, ":", "HandleVisibility", "off");
    legend(deltaAxes, "Location", "best", "Interpreter", "none");
    axesHandles = [ax; deltaAxes];
else
    coordinatesA = trackCoordinates(resultA, resultType, numel(c.XA));
    coordinatesB = trackCoordinates(resultB, resultType, numel(c.XB));
    deltaCoordinates = interp1(c.InterpolationAxisA, ...
        coordinatesA(c.InterpolationRowsA, :), c.CommonX, "linear", NaN);
    count = size(c.DataA, 2);
    axesHandles = gobjects(3 * count, 1);
    for channel = 1:count
        tab = uitab(tabGroup, "Title", char(c.Info.ChannelNames(channel)));
        layout = uigridlayout(tab, [1, 2], ColumnWidth = {'1x', '1x'}, Padding = [8, 8, 8, 8]);
        axA = uiaxes(layout); axB = uiaxes(layout);
        values = [c.DataA(:, channel); c.DataB(:, channel)];
        limits = colorLimits(values);
        drawTrack(axA, coordinatesA, c.DataA(:, channel), "A", c.Info, limits);
        drawTrack(axB, coordinatesB, c.DataB(:, channel), "B", c.Info, limits);
        bounds = [coordinatesA; coordinatesB];
        finite = all(isfinite(bounds), 2);
        xBounds = colorLimits(bounds(finite, 1)); yBounds = colorLimits(bounds(finite, 2));
        xlim(axA, xBounds); xlim(axB, xBounds); ylim(axA, yBounds); ylim(axB, yBounds);
        axDelta = newAxesTab(tabGroup, c.Info.ChannelNames(channel) + " 差值 B−A");
        amplitude = max(abs(c.Difference(:, channel)), [], "omitnan");
        amplitude = max(amplitude, eps);
        drawTrack(axDelta, deltaCoordinates, c.Difference(:, channel), ...
            "B−A（按累计距离，显示在 A 轨迹上）", c.Info, [-amplitude, amplitude]);
        axesHandles((channel - 1) * 3 + (1:3)) = [axA; axB; axDelta];
    end
end
for ax = reshape(axesHandles, 1, [])
    grid(ax, "on"); box(ax, "on");
end
summaryTab = uitab(tabGroup, "Title", "指标对比");
layout = uigridlayout(summaryTab, [2, 1], RowHeight = {60, '1x'}, Padding = [8, 8, 8, 8]);
uilabel(layout, "Text", char("A：" + labels(1) + newline + "B：" + labels(2) + ...
    newline + "差值 B−A；公共横轴范围：" + compose("%.6g ～ %.6g", c.Range(1), c.Range(2)) + ...
    " " + c.XInfo.Unit), "WordWrap", "on", "Interpreter", "none");
summaryTable = uitable(layout, "Data", c.Summary, ...
    "ColumnName", {'指标', 'A', 'B', 'B−A'}, ...
    "ColumnWidth", {'auto', 130, 130, 130}, "RowName", {});
plotInfo = struct("Format", plotFormat, "XParameter", xParameter, ...
    "Parameter", parameter, "DisplayName", c.Info.DisplayName, "Unit", c.Info.Unit, ...
    "ChannelNames", c.Info.ChannelNames, "AxesCount", numel(axesHandles), ...
    "SampleCounts", c.SampleCounts, "Minimum", min(c.Difference, [], "all", "omitnan"), ...
    "Maximum", max(c.Difference, [], "all", "omitnan"), ...
    "IsComparison", true, "Summary", c.Summary, "SummaryTable", summaryTable, "Range", c.Range);
drawnow;
end

function ax = newAxesTab(group, name)
tab = uitab(group, "Title", char(name));
layout = uigridlayout(tab, [1, 1], Padding = [8, 8, 8, 8]);
ax = uiaxes(layout);
end

function drawLines(ax, x, data, names, prefix, style)
colors = lines(size(data, 2));
for channel = 1:size(data, 2)
    plot(ax, x, data(:, channel), "LineWidth", 1.2, "LineStyle", style, ...
        "Color", colors(channel, :), "DisplayName", prefix + " · " + names(channel));
end
end

function coordinates = trackCoordinates(result, type, count)
if type == "time_domain", group = "Vehicle"; else, group = "Track"; end
assert(isfield(result, group) && isfield(result.(group), "X") && isfield(result.(group), "Y"), ...
    "FSAE:Analysis:TrackLength", "结果缺少轨迹坐标。");
x = result.(group).X(:); y = result.(group).Y(:);
assert(numel(x) >= count && numel(x) <= count + 1 && ...
    numel(y) >= count && numel(y) <= count + 1, ...
    "FSAE:Analysis:TrackLength", "轨迹坐标与参数样本数不兼容。");
coordinates = [double(x(1:count)), double(y(1:count))];
end

function drawTrack(ax, coordinates, values, name, info, limits)
valid = all(isfinite(coordinates), 2) & isfinite(values);
assert(nnz(valid) >= 2, "FSAE:Analysis:NoTrackSamples", "轨迹没有足够的有限配对样本。");
scatter(ax, coordinates(valid, 1), coordinates(valid, 2), 16, values(valid), "filled");
axis(ax, "equal"); clim(ax, limits);
xlabel(ax, "Global X (m)"); ylabel(ax, "Global Y (m)"); title(ax, name);
bar = colorbar(ax); bar.Label.String = char(axisLabel(info));
end

function limits = colorLimits(values)
values = values(isfinite(values));
assert(~isempty(values), "FSAE:Analysis:NoTrackSamples", "没有有限的赛道样本。");
limits = [min(values), max(values)];
if limits(1) == limits(2)
    padding = max(1, abs(limits(1)) * 0.05);
    limits = limits + [-padding, padding];
end
end

function label = axisLabel(info)
label = info.DisplayName + " (" + info.Unit + ")";
end
