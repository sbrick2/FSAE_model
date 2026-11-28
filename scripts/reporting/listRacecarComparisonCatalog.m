function [axisCatalog, parameterCatalog] = listRacecarComparisonCatalog(a, b, resultType)
%LISTRACECARCOMPARISONCATALOG 只提供双结果共有字段与时间/累计距离横轴。
arguments
    a (1, 1) struct
    b (1, 1) struct
    resultType (1, 1) string
end
[axisCatalog, parameterCatalog] = listRacecarAnalysisCatalog(a, resultType);
[axesB, parametersB] = listRacecarAnalysisCatalog(b, resultType);
axisCatalog = sharedRows(axisCatalog, axesB);
parameterCatalog = sharedRows(parameterCatalog, parametersB);
allowed = ["Time", "Distance", "Track.EventDistance", ...
    "SpeedProfile.Time", "SpeedProfile.ProgressS"];
axisCatalog = axisCatalog(ismember(axisCatalog.Path, allowed), :);
assert(~isempty(axisCatalog) && ~isempty(parameterCatalog), ...
    "FSAE:Analysis:ComparisonCatalog", "两组结果没有共有的时间/累计距离横轴或分析参数。");
end

function a = sharedRows(a, b)
[present, indices] = ismember(a.Path, b.Path);
rows = find(present);
rows = rows(a.Unit(rows) == b.Unit(indices(rows)));
a = a(rows, :);
end
