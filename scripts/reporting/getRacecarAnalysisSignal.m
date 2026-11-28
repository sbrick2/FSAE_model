function [data, info] = getRacecarAnalysisSignal(result, resultType, parameter)
%GETRACECARANALYSISSIGNAL 提取原始或派生分析信号及显示单位。
arguments
    result (1, 1) struct
    resultType (1, 1) string {mustBeMember(resultType, ["time_domain", "quasi_static"])}
    parameter (1, 1) string
end
if startsWith(parameter, "Derived.")
    derived = deriveRacecarAnalysisSignals(result, resultType);
    row = derived(derived.Path == parameter, :);
    assert(height(row) == 1, "FSAE:Analysis:UnknownDerivedField", ...
        "派生分析字段不存在：%s。", parameter);
    data = row.Data{1};
    info = struct("Path", parameter, "DisplayName", row.DisplayName(1), ...
        "Unit", row.Unit(1), "SourceUnit", row.Unit(1), ...
        "IsWheel", size(data, 2) == 4, "ChannelNames", row.ChannelNames{1});
elseif resultType == "time_domain"
    [data, info] = getLapResultSignal(result, parameter);
else
    parts = split(parameter, ".");
    assert(numel(parts) == 2 && isfield(result, parts(1)) && ...
        isstruct(result.(parts(1))) && isfield(result.(parts(1)), parts(2)), ...
        "FSAE:Analysis:UnknownQuasiField", "准静态分析字段不存在：%s。", parameter);
    data = result.(parts(1)).(parts(2));
    assert((isnumeric(data) || islogical(data)) && ~isempty(data), ...
        "FSAE:Analysis:InvalidQuasiField", "准静态分析字段不是非空数值数组：%s。", parameter);
    info = quasiRawSignalInfo(parameter);
    info.SourceUnit = info.Unit;
    info.IsWheel = size(data, 2) == 4;
    info.ChannelNames = "标量";
end
data = double(data);
if isvector(data), data = data(:); end
count = size(data, 2);
if count == 1
    info.ChannelNames = info.DisplayName;
elseif count == 4
    info.ChannelNames = ["FL"; "FR"; "RL"; "RR"];
elseif numel(info.ChannelNames) ~= count
    info.ChannelNames = "通道 " + (1:count)';
end
end

function info = quasiRawSignalInfo(path)
info = struct("Path", path, "DisplayName", path, "Unit", "1");
switch path
    case "SpeedProfile.Speed"
        info.DisplayName = "车速"; info.Unit = "m/s";
    case "SpeedProfile.Time"
        info.DisplayName = "仿真时间"; info.Unit = "s";
    case "SpeedProfile.ProgressS"
        info.DisplayName = "赛道累计距离"; info.Unit = "m";
    case "SpeedProfile.LateralAcceleration"
        info.DisplayName = "横向加速度"; info.Unit = "m/s^2";
    case "SpeedProfile.CurvatureSpeedLimit"
        info.DisplayName = "曲率限速"; info.Unit = "m/s";
    case {"SpeedProfile.Curvature", "Track.Curvature"}
        info.DisplayName = "赛道曲率"; info.Unit = "1/m";
    case "Track.ReferenceSpeed"
        info.DisplayName = "参考速度"; info.Unit = "m/s";
    case "Track.Heading"
        info.DisplayName = "赛道航向角"; info.Unit = "rad";
    case {"Track.LeftHalfWidth", "Track.RightHalfWidth"}
        info.DisplayName = "赛道半宽"; info.Unit = "m";
    case {"Track.X", "Track.Y"}
        info.DisplayName = "赛道坐标"; info.Unit = "m";
end
end
