function [effectiveRadiusM, unloadedRadiusM] = resolveTireProfileRadii(profile)
%RESOLVETIREPROFILERADII 解析轮胎档案的有效滚动半径与标称自由半径（单位 m）。

arguments
    profile (1, 1) struct
end

unloadedRadiusM = parseNominalUnloadedRadius(string(profile.TireID));

effectiveRadiusM = NaN;
if isfield(profile, "Reference") && isfield(profile.Reference, "EffectiveRadiusM")
    candidate = double(profile.Reference.EffectiveRadiusM);
    if isscalar(candidate) && isfinite(candidate) && candidate > 0.10 && candidate < 0.50
        effectiveRadiusM = candidate;
    end
end

if ~isfinite(effectiveRadiusM)
    if isfinite(unloadedRadiusM)
        effectiveRadiusM = 0.97 * unloadedRadiusM;
    else
        effectiveRadiusM = 0.20;
    end
end

if ~isfinite(unloadedRadiusM)
    unloadedRadiusM = effectiveRadiusM;
end
end

function radiusM = parseNominalUnloadedRadius(tireID)
radiusM = NaN;

% 1. 公制格式，例如 "205/470R13" 或 "205/510R13"
metricTok = regexp(tireID, "/(\d{3})R\d+", "tokens", "once");
if ~isempty(metricTok)
    diameterMm = str2double(metricTok{1});
    if isfinite(diameterMm) && diameterMm > 200
        radiusM = diameterMm / 2000.0;
        return
    end
end

% 2. 标准英制格式，例如 "16x7.5-10"、"18.0 x 7.5 10"、"20.5 x 7.0 13"、"20x7-13"
inchTok = regexp(tireID, "(\d+(?:\.\d+)?)\s*x\s*\d+(?:\.\d+)?(?:\s*-\s*|\s+)\d+", "tokens", "once");
if ~isempty(inchTok)
    diameterIn = str2double(inchTok{1});
    if isfinite(diameterIn) && diameterIn > 8 && diameterIn < 30
        radiusM = diameterIn * 0.0254 / 2.0;
        return
    end
end

% 3. 斜杠英制格式（宽 / 外径 轮辋），例如 "6.0 / 18.0 10"
slashInchTok = regexp(tireID, "\d+(?:\.\d+)?\s*/\s*(\d+(?:\.\d+)?)\s+\d+", "tokens", "once");
if ~isempty(slashInchTok)
    diameterIn = str2double(slashInchTok{1});
    if isfinite(diameterIn) && diameterIn > 8 && diameterIn < 30
        radiusM = diameterIn * 0.0254 / 2.0;
    end
end
end
