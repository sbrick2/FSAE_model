function [data, info] = getLapResultSignal(result, parameter, plotCfg)
%GETLAPRESULTSIGNAL 提取圈速结果字段并执行显示层单位转换。
%   [DATA, INFO] = GETLAPRESULTSIGNAL(RESULT, PARAMETER, PLOT CFG) 提取
%   标量或 Nx4 时序字段，按 plotCfg.Wheel.Channels 选择四轮通道，并把
%   m/s、rad、rad/s 按显示配置转换为 km/h、deg、rpm。结果内部单位不变。
%   四轮列顺序固定为 [FL, FR, RL, RR]。
%
%   支持的横轴包括 Time、Distance、Track.EventDistance、Track.PathS、
%   Track.Progress、Vehicle.X 和 Vehicle.Y；纵轴可为结果中任意可绘制的
%   数值字段。不存在的字段会打印相近字段和完整字段清单。

arguments
    result (1, 1) struct
    parameter (1, 1) string
    plotCfg (1, 1) struct = struct
end

available = listLapResultFields(result);
match = find(strcmpi(available, parameter), 1);
if isempty(match)
    similar = available(contains(lower(available), lower(parameter)) | ...
        contains(lower(parameter), lower(available)));
    if isempty(similar)
        similar = available(1:min(10, numel(available)));
    end
    error("FSAE:Lap:UnknownResultField", ...
        "结果字段 '%s' 不存在。相近字段：%s。全部可用字段：%s。", ...
        parameter, strjoin(similar, ", "), strjoin(available, ", "));
end
parameter = available(match);
data = readResultPath(result, parameter);
[info, scaleFactor] = getLapResultSignalInfo(parameter, plotCfg);

if isempty(data)
    info.Unit = info.SourceUnit;
    return
end
data = double(data);
if size(data, 2) == 4
    info.IsWheel = true;
end
if info.IsWheel && size(data, 2) == 4
    channels = getWheelChannels(plotCfg);
    channelIndex = arrayfun(@(name) find(["FL", "FR", "RL", "RR"] == name, 1), channels);
    data = data(:, channelIndex);
    info.ChannelNames = channels;
else
    info.ChannelNames = "标量";
end

data = data * scaleFactor;
end

function value = readResultPath(result, path)
if any(path == ["Time", "Distance"])
    value = result.(char(path));
    return
end
parts = split(path, ".");
if numel(parts) ~= 2 || ~isfield(result, char(parts(1))) || ...
        ~isfield(result.(char(parts(1))), char(parts(2)))
    value = [];
else
    value = result.(char(parts(1))).(char(parts(2)));
end
end

function channels = getWheelChannels(plotCfg)
channels = ["FL", "FR", "RL", "RR"];
if isfield(plotCfg, "Wheel") && isfield(plotCfg.Wheel, "Channels")
    channels = string(plotCfg.Wheel.Channels);
end
validChannels = ["FL", "FR", "RL", "RR"];
if isempty(channels) || any(~ismember(channels, validChannels)) || ...
        numel(unique(channels)) ~= numel(channels)
    error("FSAE:Lap:InvalidWheelChannels", ...
        "Wheel.Channels 收到 %s，允许值为 FL、FR、RL、RR 且不得重复。", ...
        strjoin(channels, ", "));
end
end
