function comparison = compareRacecarAnalysisResults(resultA, resultB, resultType, xParameter, parameter)
%COMPARERACECARANALYSISRESULTS 在公共横轴范围内计算 B-A，不外推。
% 重复横轴保留最后一个样本；拒绝回退横轴，防止多圈数据被排序混合。
% 缺失纵轴样本保留 NaN，插值不会跨越这些样本补值。
arguments
    resultA (1, 1) struct
    resultB (1, 1) struct
    resultType (1, 1) string {mustBeMember(resultType, ["time_domain", "quasi_static"])}
    xParameter (1, 1) string
    parameter (1, 1) string
end
[dataA, info] = getRacecarAnalysisSignal(resultA, resultType, parameter);
[dataB, infoB] = getRacecarAnalysisSignal(resultB, resultType, parameter);
[xA, xInfo] = getRacecarAnalysisSignal(resultA, resultType, xParameter);
[xB, xInfoB] = getRacecarAnalysisSignal(resultB, resultType, xParameter);
assert(size(dataA, 2) == size(dataB, 2) && ...
    isequal(string(info.ChannelNames(:)), string(infoB.ChannelNames(:))), ...
    "FSAE:Analysis:ComparisonChannels", "两组结果的所选参数通道不一致。");
assert(info.Unit == infoB.Unit && xInfo.Unit == xInfoB.Unit, ...
    "FSAE:Analysis:ComparisonUnits", "两组结果的显示单位不一致。");
[xA, dataA] = alignRows(xA, dataA);
[xB, dataB] = alignRows(xB, dataB);
[axisA, uniqueA] = interpolationAxis(xA);
[axisB, uniqueB] = interpolationAxis(xB);
range = [max(axisA(1), axisB(1)), min(axisA(end), axisB(end))];
assert(range(1) < range(2), "FSAE:Analysis:ComparisonOverlap", ...
    "两组结果没有可比较的公共横轴范围。请选择时间或累计距离。");
commonX = unique([axisA; axisB]);
commonX = commonX(commonX >= range(1) & commonX <= range(2));
alignedA = interp1(axisA, dataA(uniqueA, :), commonX, "linear", NaN);
alignedB = interp1(axisB, dataB(uniqueB, :), commonX, "linear", NaN);
difference = alignedB - alignedA;
counts = sum(isfinite(difference), 1);
assert(all(counts >= 2), "FSAE:Analysis:ComparisonSamples", ...
    "所选参数的部分通道在公共范围内没有至少两个有效配对样本。");
summary = metricSummary(resultA, resultB, resultType, dataA, dataB, difference, info);
comparison = struct("XA", xA, "XB", xB, "DataA", dataA, "DataB", dataB, ...
    "CommonX", commonX, "AlignedA", alignedA, "AlignedB", alignedB, ...
    "Difference", difference, "Range", range, "SampleCounts", counts(:), ...
    "Info", info, "XInfo", xInfo, "Summary", summary, ...
    "InterpolationAxisA", axisA, "InterpolationRowsA", uniqueA);
end

function [x, data] = alignRows(x, data)
assert(isvector(x) && abs(numel(x) - size(data, 1)) <= 1, ...
    "FSAE:Analysis:FieldLength", "横轴与参数样本数不兼容。");
count = min(numel(x), size(data, 1));
x = double(x(1:count)); x = x(:);
data = data(1:count, :);
data(~isfinite(data)) = NaN;
end

function [axisValues, rows] = interpolationAxis(x)
rows = find(isfinite(x));
values = x(rows);
assert(numel(values) >= 2 && all(diff(values) >= 0), ...
    "FSAE:Analysis:ComparisonAxis", ...
    "对比横轴必须单调递增或不减。请选时间或累计距离，不要选循环单圈弧长。");
[axisValues, last] = unique(values, "last");
rows = rows(last);
assert(numel(axisValues) >= 2, "FSAE:Analysis:ComparisonAxis", ...
    "对比横轴必须至少包含两个不同的有限值。");
end

function summary = metricSummary(a, b, resultType, dataA, dataB, delta, info)
if resultType == "time_domain"
    paths = ["Metrics.LapTime", "Metrics.EventTime"];
    metrics = ["圈速/赛事计时 (s)"; "仿真总时长 (s)"];
else
    paths = ["EventMetric.Time", "SpeedProfile.LapTime"];
    metrics = ["圈速/赛事计时 (s)"; "全程圈时 (s)"];
end
valuesA = [finiteScalar(a, paths(1)); finiteScalar(a, paths(2))];
valuesB = [finiteScalar(b, paths(1)); finiteScalar(b, paths(2))];
if resultType == "time_domain"
    valuesA(1) = validTiming(a, valuesA(1), "Metrics.EventTiming");
    valuesB(1) = validTiming(b, valuesB(1), "Metrics.EventTiming");
else
    valuesA(1) = validTiming(a, valuesA(1), "EventMetric");
    valuesB(1) = validTiming(b, valuesB(1), "EventMetric");
    valuesA(2) = validTiming(a, valuesA(2), "SpeedProfile");
    valuesB(2) = validTiming(b, valuesB(2), "SpeedProfile");
end
changes = valuesB - valuesA;
for channel = 1:size(dataA, 2)
    label = string(info.ChannelNames(channel)) + " (" + info.Unit + ")";
    statsA = statistics(dataA(:, channel));
    statsB = statistics(dataB(:, channel));
    statsDelta = statistics(delta(:, channel));
    metrics = [metrics; label + " 全结果最小值"; label + " 全结果最大值"; ...
        label + " 全结果均值"; label + " 公共范围差值最小值"; ...
        label + " 公共范围差值最大值"; label + " 公共范围差值均值"]; %#ok<AGROW>
    valuesA = [valuesA; statsA; NaN(3, 1)]; %#ok<AGROW>
    valuesB = [valuesB; statsB; NaN(3, 1)]; %#ok<AGROW>
    changes = [changes; statsB - statsA; statsDelta]; %#ok<AGROW>
end
summary = table(metrics, valuesA, valuesB, changes, ...
    VariableNames = ["Metric", "A", "B", "BMinusA"]);
end

function values = statistics(data)
data = data(isfinite(data));
if isempty(data), values = NaN(3, 1); return; end
values = [min(data); max(data); mean(data)];
end

function value = finiteScalar(result, path)
value = NaN;
candidate = readPath(result, path);
if isnumeric(candidate) && isscalar(candidate) && isfinite(candidate)
    value = double(candidate);
end
end

function value = validTiming(result, value, path)
timing = readPath(result, path);
if isstruct(timing) && isscalar(timing) && isfield(timing, "IsValid") && ...
        isscalar(timing.IsValid) && isequal(timing.IsValid, false)
    value = NaN;
end
end

function value = readPath(result, path)
value = result;
for part = reshape(split(path, "."), 1, [])
    if ~isstruct(value) || ~isscalar(value) || ~isfield(value, part)
        value = []; return
    end
    value = value.(part);
end
end
