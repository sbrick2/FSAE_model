function result = evaluateTireModelCharacteristics(profile, model, relaxation, options)
%EVALUATETIREMODELCHARACTERISTICS 计算指定轮胎模型与工况的稳态、联合滑移、松弛与覆盖域特性。
%   输出结构体用于嵌入式 APP 面板与独立多标签图窗的统一绘制，兼容 MF62、MF62 松弛与 TTC Map。

arguments
    profile (1, 1) struct
    model (1, 1) string {mustBeMember(model, ["mf62", "mf62_relaxation", "ttc_map"])}
    relaxation (1, 1) struct
    options.NormalLoadN (1, 1) double {mustBeFinite, mustBeNonnegative} = 667
    options.NormalLoadsN (1, :) double {mustBeFinite, mustBeNonnegative} = []
    options.CamberDeg (1, 1) double {mustBeFinite} = 0
    options.CamberAnglesDeg (1, :) double {mustBeFinite} = [-4, -2, 0, 2, 4]
    options.RoadGripScale (1, 1) double {mustBeFinite, mustBeNonnegative} = 1
    options.RoadMuLimit (1, 1) double {mustBeNonnegative} = Inf
    options.TransportSpeedMps (1, 1) double {mustBeFinite} = 10
    options.SlipRatioRange (1, 2) double {mustBeFinite} = [-0.25, 0.25]
    options.SlipAngleRangeDeg (1, 2) double {mustBeFinite} = [-15, 15]
    options.CombinedSlipRatios (1, :) double {mustBeFinite} = [0, 0.05, 0.10, 0.15]
    options.CombinedSlipAnglesDeg (1, :) double {mustBeFinite} = [-9, -6, -3, 0, 3, 6, 9]
    options.PointCount (1, 1) double {mustBeInteger, mustBeGreaterThanOrEqual(options.PointCount, 21)} = 201
    options.CombinedGridPointCount (1, 1) double {mustBeInteger, mustBeGreaterThanOrEqual(options.CombinedGridPointCount, 11)} = 51
    options.AutoSmooth (1, 1) logical = true
    options.SmoothingFraction (1, 1) double {mustBeFinite, mustBeGreaterThan(options.SmoothingFraction, 0), mustBeLessThanOrEqual(options.SmoothingFraction, 0.25)} = 0.1
end

assert(options.SlipRatioRange(1) < options.SlipRatioRange(2), ...
    "FSAE:TireAnalysis:SlipRatioRange", ...
    "SlipRatioRange must be strictly increasing.");
assert(options.SlipAngleRangeDeg(1) < options.SlipAngleRangeDeg(2), ...
    "FSAE:TireAnalysis:SlipAngleRange", ...
    "SlipAngleRangeDeg must be strictly increasing.");

capabilities = detectCapabilities(profile, model, relaxation);
operatingLoad = options.NormalLoadN;
normalLoads = resolveNormalLoads(options.NormalLoadsN, operatingLoad, profile, model);
slipRatioRange = resolveSlipRatioRange(options.SlipRatioRange, profile, model);
slipAngleRangeDeg = resolveSlipAngleRange(options.SlipAngleRangeDeg, profile, model);
camberAnglesDeg = resolveCamberAngles(options.CamberAnglesDeg, options.CamberDeg, profile, model);
combinedSlipAnglesDeg = resolveCombinedSlipAngles(options.CombinedSlipAnglesDeg, profile, model);
combinedSlipRatios = resolveCombinedSlipRatios(options.CombinedSlipRatios, profile, model);

kappa = linspace(slipRatioRange(1), slipRatioRange(2), options.PointCount).';
alphaDeg = linspace(slipAngleRangeDeg(1), slipAngleRangeDeg(2), options.PointCount).';
alphaRad = deg2rad(alphaDeg);
operatingCamberRad = deg2rad(options.CamberDeg);

% 纯侧向与外倾影响在所有模式下均支持
loadCount = numel(normalLoads);
alphaMatrix = repmat(alphaRad, 1, loadCount);
loadMatrixAlpha = repmat(normalLoads, numel(alphaRad), 1);
camberMatrixAlpha = repmat(operatingCamberRad, numel(alphaRad), loadCount);
[~, pureLateralFy, pureLateralOod] = evalModel( ...
    model, zeros(size(alphaMatrix)), alphaMatrix, camberMatrixAlpha, loadMatrixAlpha, ...
    options.RoadGripScale, options.RoadMuLimit, profile);

camberCount = numel(camberAnglesDeg);
camberAlpha = repmat(alphaRad, 1, camberCount);
camberGrid = repmat(deg2rad(camberAnglesDeg), numel(alphaRad), 1);
camberLoadGrid = repmat(operatingLoad, numel(alphaRad), camberCount);
[~, camberFy, camberOod] = evalModel( ...
    model, zeros(size(camberAlpha)), camberAlpha, camberGrid, camberLoadGrid, ...
    options.RoadGripScale, options.RoadMuLimit, profile);

if capabilities.LayoutMode == "ttc_lateral_map"
    pureLongitudinalFx = NaN(numel(kappa), loadCount);
    pureLongitudinalAvailable = false;
    longQueryCount = 0;
    longOodCount = 0;

    combinedKappa = struct("Available", false, "AnglesDeg", options.CombinedSlipAnglesDeg, ...
        "Fx", [], "Fy", [], "OutOfDomainCount", 0, "QueryCount", 0, "LoadN", operatingLoad, "CamberDeg", options.CamberDeg);
    combinedAlpha = struct("Available", false, "SlipRatios", options.CombinedSlipRatios, ...
        "Fx", [], "Fy", [], "OutOfDomainCount", 0, "QueryCount", 0, "LoadN", operatingLoad, "CamberDeg", options.CamberDeg);
    combinedGrid = struct("Available", false, "Kappa", [], "AlphaDeg", [], ...
        "Fx", [], "Fy", [], "ForceCoefficient", [], "OutOfDomainCount", 0, "QueryCount", 0, ...
        "LoadN", operatingLoad, "CamberDeg", options.CamberDeg);
else
    kappaMatrix = repmat(kappa, 1, loadCount);
    loadMatrixKappa = repmat(normalLoads, numel(kappa), 1);
    camberMatrixKappa = repmat(operatingCamberRad, numel(kappa), loadCount);
    [pureLongitudinalFx, ~, pureLongitudinalOod] = evalModel( ...
        model, kappaMatrix, zeros(size(kappaMatrix)), camberMatrixKappa, loadMatrixKappa, ...
        options.RoadGripScale, options.RoadMuLimit, profile);
    pureLongitudinalAvailable = true;
    longQueryCount = numel(pureLongitudinalOod);
    longOodCount = nnz(pureLongitudinalOod);

    combAngles = combinedSlipAnglesDeg(:).';
    combKappaAlpha = repmat(deg2rad(combAngles), numel(kappa), 1);
    combKappaInput = repmat(kappa, 1, numel(combAngles));
    combKappaCamber = repmat(operatingCamberRad, size(combKappaInput));
    combKappaLoad = repmat(operatingLoad, size(combKappaInput));
    [ckFx, ckFy, ckOod] = evalModel( ...
        model, combKappaInput, combKappaAlpha, combKappaCamber, combKappaLoad, ...
        options.RoadGripScale, options.RoadMuLimit, profile);
    combinedKappa = struct( ...
        "Available", true, ...
        "AnglesDeg", combAngles, ...
        "Fx", ckFx, ...
        "Fy", ckFy, ...
        "OutOfDomainCount", nnz(ckOod), ...
        "QueryCount", numel(ckOod), ...
        "LoadN", operatingLoad, ...
        "CamberDeg", options.CamberDeg);

    combSlips = combinedSlipRatios(:).';
    combAlphaInput = repmat(alphaRad, 1, numel(combSlips));
    combAlphaKappa = repmat(combSlips, numel(alphaRad), 1);
    combAlphaCamber = repmat(operatingCamberRad, size(combAlphaInput));
    combAlphaLoad = repmat(operatingLoad, size(combAlphaInput));
    [caFx, caFy, caOod] = evalModel( ...
        model, combAlphaKappa, combAlphaInput, combAlphaCamber, combAlphaLoad, ...
        options.RoadGripScale, options.RoadMuLimit, profile);
    combinedAlpha = struct( ...
        "Available", true, ...
        "SlipRatios", combSlips, ...
        "Fx", caFx, ...
        "Fy", caFy, ...
        "OutOfDomainCount", nnz(caOod), ...
        "QueryCount", numel(caOod), ...
        "LoadN", operatingLoad, ...
        "CamberDeg", options.CamberDeg);

    gridKappa = linspace(slipRatioRange(1), slipRatioRange(2), options.CombinedGridPointCount);
    gridAlphaDeg = linspace(slipAngleRangeDeg(1), slipAngleRangeDeg(2), options.CombinedGridPointCount);
    [gridK, gridA] = meshgrid(gridKappa, gridAlphaDeg);
    [gridFx, gridFy, gridOod] = evalModel( ...
        model, gridK, deg2rad(gridA), repmat(operatingCamberRad, size(gridK)), ...
        repmat(operatingLoad, size(gridK)), options.RoadGripScale, options.RoadMuLimit, profile);
    if operatingLoad > 0
        forceCoeff = hypot(gridFx, gridFy) ./ operatingLoad;
    else
        forceCoeff = zeros(size(gridFx));
    end
    combinedGrid = struct( ...
        "Available", true, ...
        "Kappa", gridK, ...
        "AlphaDeg", gridA, ...
        "Fx", gridFx, ...
        "Fy", gridFy, ...
        "ForceCoefficient", forceCoeff, ...
        "OutOfDomainCount", nnz(gridOod), ...
        "QueryCount", numel(gridOod), ...
        "LoadN", operatingLoad, ...
        "CamberDeg", options.CamberDeg);
end

% 可选 Savitzky-Golay 平滑，并对极限上限和零附着重新限幅
if options.AutoSmooth
    if pureLongitudinalAvailable
        pureLongitudinalFx = smoothCurveMatrix(pureLongitudinalFx, options.SmoothingFraction);
        pureLongitudinalFx = clampPureForces(pureLongitudinalFx, normalLoads, options.RoadGripScale, options.RoadMuLimit);
    end
    pureLateralFy = smoothCurveMatrix(pureLateralFy, options.SmoothingFraction);
    pureLateralFy = clampPureForces(pureLateralFy, normalLoads, options.RoadGripScale, options.RoadMuLimit);

    camberFy = smoothCurveMatrix(camberFy, options.SmoothingFraction);
    camberFy = clampPureForces(camberFy, repmat(operatingLoad, 1, camberCount), options.RoadGripScale, options.RoadMuLimit);

    if combinedKappa.Available
        combinedKappa.Fx = smoothCurveMatrix(combinedKappa.Fx, options.SmoothingFraction);
        combinedKappa.Fy = smoothCurveMatrix(combinedKappa.Fy, options.SmoothingFraction);
        [combinedKappa.Fx, combinedKappa.Fy] = clampCombinedForces( ...
            combinedKappa.Fx, combinedKappa.Fy, operatingLoad, options.RoadGripScale, options.RoadMuLimit);
    end
    if combinedAlpha.Available
        combinedAlpha.Fx = smoothCurveMatrix(combinedAlpha.Fx, options.SmoothingFraction);
        combinedAlpha.Fy = smoothCurveMatrix(combinedAlpha.Fy, options.SmoothingFraction);
        [combinedAlpha.Fx, combinedAlpha.Fy] = clampCombinedForces( ...
            combinedAlpha.Fx, combinedAlpha.Fy, operatingLoad, options.RoadGripScale, options.RoadMuLimit);
    end
end

pureLongitudinal = struct( ...
    "Available", pureLongitudinalAvailable, ...
    "Fx", pureLongitudinalFx, ...
    "MuX", computeNormalizedForce(pureLongitudinalFx, normalLoads), ...
    "OutOfDomainCount", longOodCount, ...
    "QueryCount", longQueryCount);

pureLateral = struct( ...
    "Available", true, ...
    "Fy", pureLateralFy, ...
    "MuY", computeNormalizedForce(pureLateralFy, normalLoads), ...
    "OutOfDomainCount", nnz(pureLateralOod), ...
    "QueryCount", numel(pureLateralOod));

camberSweep = struct( ...
    "Available", true, ...
    "AnglesDeg", camberAnglesDeg, ...
    "Fy", camberFy, ...
    "LoadN", operatingLoad, ...
    "OutOfDomainCount", nnz(camberOod), ...
    "QueryCount", numel(camberOod));

characteristics = summarizePureSlip(kappa, alphaRad, normalLoads, pureLongitudinalFx, pureLateralFy);
relaxationResult = evaluateRelaxationStep(profile, model, relaxation, operatingLoad, ...
    options.CamberDeg, options.RoadGripScale, options.RoadMuLimit, options.TransportSpeedMps, capabilities);
mapCoverage = extractMapCoverage(profile);

totalOod = pureLongitudinal.OutOfDomainCount + pureLateral.OutOfDomainCount + ...
    camberSweep.OutOfDomainCount + combinedKappa.OutOfDomainCount + ...
    combinedAlpha.OutOfDomainCount + combinedGrid.OutOfDomainCount;
totalQueries = pureLongitudinal.QueryCount + pureLateral.QueryCount + ...
    camberSweep.QueryCount + combinedKappa.QueryCount + ...
    combinedAlpha.QueryCount + combinedGrid.QueryCount;
outOfDomainPercent = 100 * totalOod / max(totalQueries, 1);

chartSpecs = buildChartSpecs(capabilities);
note = buildSummaryNote(model, capabilities, relaxationResult, outOfDomainPercent, options.AutoSmooth, options.PointCount, options.SmoothingFraction);

result = struct( ...
    "ProfileName", string(profile.Name), ...
    "TireID", string(profile.TireID), ...
    "Model", model, ...
    "OperatingLoadN", operatingLoad, ...
    "NormalLoadsN", normalLoads, ...
    "CamberDeg", options.CamberDeg, ...
    "CamberAnglesDeg", camberAnglesDeg, ...
    "RoadGripScale", options.RoadGripScale, ...
    "RoadMuLimit", options.RoadMuLimit, ...
    "TransportSpeedMps", options.TransportSpeedMps, ...
    "SlipRatioRange", slipRatioRange, ...
    "SlipAngleRangeDeg", slipAngleRangeDeg, ...
    "Kappa", kappa, ...
    "AlphaDeg", alphaDeg, ...
    "AlphaRad", alphaRad, ...
    "Capabilities", capabilities, ...
    "PureLongitudinal", pureLongitudinal, ...
    "PureLateral", pureLateral, ...
    "CamberSweep", camberSweep, ...
    "CombinedKappa", combinedKappa, ...
    "CombinedAlpha", combinedAlpha, ...
    "CombinedGrid", combinedGrid, ...
    "Characteristics", characteristics, ...
    "Relaxation", relaxationResult, ...
    "MapCoverage", mapCoverage, ...
    "ChartSpecs", chartSpecs, ...
    "OutOfDomainPercent", outOfDomainPercent, ...
    "Smoothing", struct( ...
        "Enabled", options.AutoSmooth, ...
        "Method", "Savitzky-Golay", ...
        "Fraction", options.SmoothingFraction, ...
        "WindowPoints", automaticSmoothingWindow(options.PointCount, options.SmoothingFraction)), ...
    "Note", note);
end

function capabilities = detectCapabilities(profile, model, relaxation)
hasRelaxation = all(isfield(relaxation, ["NormalLoadN", "SigmaXM", "SigmaYM", "MinimumSpeedMps"])) && ...
    ~isempty(relaxation.NormalLoadN);
if model == "mf62" || model == "mf62_relaxation"
    capabilities = struct( ...
        "SupportsLongitudinal", true, ...
        "SupportsLateral", true, ...
        "SupportsCombinedSlip", true, ...
        "SupportsRelaxation", hasRelaxation, ...
        "LayoutMode", "full", ...
        "Notes", "MF62 解析模型支持全套纯滑移、载荷敏感、外倾与联合滑移扫描。");
    return
end

points = double(profile.Map.Points);
tolerance = 1.0e-6;
hasLongitudinal = any(abs(points(:, 1)) > tolerance);
hasLateral = any(abs(points(:, 2)) > tolerance);
hasCombined = any(abs(points(:, 1)) > tolerance & abs(points(:, 2)) > tolerance);
if hasLateral && (~hasLongitudinal || ~hasCombined)
    layoutMode = "ttc_lateral_map";
    notes = "当前 TTC Map 仅包含纯侧向样本（kappa≈0），已自动切换为侧向特性与数据域覆盖诊断视图。";
else
    layoutMode = "ttc_full_map";
    notes = "TTC Map 支持多维数据映射特性扫描。";
end
capabilities = struct( ...
    "SupportsLongitudinal", hasLongitudinal, ...
    "SupportsLateral", hasLateral, ...
    "SupportsCombinedSlip", hasCombined, ...
    "SupportsRelaxation", false, ...
    "LayoutMode", layoutMode, ...
    "Notes", notes);
end

function normalLoads = resolveNormalLoads(requestedLoads, operatingLoad, profile, model)
if isempty(requestedLoads)
    if operatingLoad > 0
        normalLoads = operatingLoad .* [0.50, 0.75, 1.00, 1.25, 1.50];
    else
        normalLoads = 0;
    end
    if model == "ttc_map"
        lowerLoad = profile.Map.LowerBound(4);
        upperLoad = profile.Map.UpperBound(4);
        inRange = normalLoads(normalLoads >= lowerLoad & normalLoads <= upperLoad);
        if ~isempty(inRange)
            normalLoads = inRange;
        else
            normalLoads = operatingLoad;
        end
    end
else
    normalLoads = sort(unique(requestedLoads(:).'));
end
normalLoads = normalLoads(:).';
end

function slipRatioRange = resolveSlipRatioRange(requestedRange, profile, model)
slipRatioRange = requestedRange;
if model ~= "ttc_map"
    return
end
lowerKappa = double(profile.Map.LowerBound(1));
upperKappa = double(profile.Map.UpperBound(1));
if upperKappa - lowerKappa <= 1e-4
    return
end
effective = [max(requestedRange(1), lowerKappa), min(requestedRange(2), upperKappa)];
if effective(1) < effective(2)
    slipRatioRange = effective;
else
    slipRatioRange = [lowerKappa, upperKappa];
end
end

function slipAngleRangeDeg = resolveSlipAngleRange(requestedDeg, profile, model)
slipAngleRangeDeg = requestedDeg;
if model ~= "ttc_map"
    return
end
lowerBound = double(profile.Map.LowerBound);
upperBound = double(profile.Map.UpperBound);
mapAlphaDeg = rad2deg([lowerBound(2), upperBound(2)]);
effective = [max(requestedDeg(1), mapAlphaDeg(1)), min(requestedDeg(2), mapAlphaDeg(2))];
if effective(1) < effective(2)
    slipAngleRangeDeg = effective;
else
    slipAngleRangeDeg = mapAlphaDeg;
end
end

function anglesDeg = resolveCombinedSlipAngles(requestedAnglesDeg, profile, model)
anglesDeg = requestedAnglesDeg;
if model ~= "ttc_map"
    return
end
lowerDeg = rad2deg(double(profile.Map.LowerBound(2))) - 1e-9;
upperDeg = rad2deg(double(profile.Map.UpperBound(2))) + 1e-9;
inside = anglesDeg(anglesDeg >= lowerDeg & anglesDeg <= upperDeg);
if ~isempty(inside)
    anglesDeg = inside;
else
    anglesDeg = 0;
end
end

function ratios = resolveCombinedSlipRatios(requestedRatios, profile, model)
ratios = requestedRatios;
if model ~= "ttc_map"
    return
end
lowerKappa = double(profile.Map.LowerBound(1)) - 1e-9;
upperKappa = double(profile.Map.UpperBound(1)) + 1e-9;
inside = ratios(ratios >= lowerKappa & ratios <= upperKappa);
if ~isempty(inside)
    ratios = inside;
else
    ratios = 0;
end
end

function camberAnglesDeg = resolveCamberAngles(requestedAnglesDeg, operatingCamberDeg, profile, model)
camberAnglesDeg = sort(unique([requestedAnglesDeg(:).', operatingCamberDeg]));
if model ~= "ttc_map"
    return
end
lowerCamber = rad2deg(double(profile.Map.LowerBound(3))) - 1e-9;
upperCamber = rad2deg(double(profile.Map.UpperBound(3))) + 1e-9;
inside = camberAnglesDeg(camberAnglesDeg >= lowerCamber & camberAnglesDeg <= upperCamber);
if ~isempty(inside)
    camberAnglesDeg = inside;
else
    camberAnglesDeg = operatingCamberDeg;
end
end

function [forceX, forceY, outOfDomain] = evalModel( ...
        model, slipRatio, slipAngle, camberAngle, normalLoad, roadGripScale, roadMuLimit, profile)
gripInput = roadGripScale .* ones(size(slipRatio));
limitInput = roadMuLimit .* ones(size(slipRatio));
if model == "ttc_map"
    [forceX, forceY, ~, ~, outOfDomain] = evaluateTTCMap( ...
        slipRatio, slipAngle, camberAngle, normalLoad, gripInput, limitInput, profile);
    % 仅在单条曲线存在域内点时掩码超域部分；若整条曲线都在域外则保留边界截断值以便展示
    for col = 1:size(outOfDomain, 2)
        if any(~outOfDomain(:, col))
            forceX(outOfDomain(:, col), col) = NaN;
            forceY(outOfDomain(:, col), col) = NaN;
        end
    end
else
    [forceX, forceY] = evaluateTireMF62( ...
        slipRatio, slipAngle, camberAngle, normalLoad, gripInput, limitInput, profile);
    outOfDomain = false(size(forceX));
end
end

function data = smoothCurveMatrix(data, fraction)
if isempty(data)
    return
end
targetWindow = automaticSmoothingWindow(size(data, 1), fraction);
for column = 1:size(data, 2)
    finiteMask = isfinite(data(:, column));
    transitions = diff([false; finiteMask; false]);
    runStarts = find(transitions == 1);
    runEnds = find(transitions == -1) - 1;
    for runIndex = 1:numel(runStarts)
        indices = runStarts(runIndex):runEnds(runIndex);
        window = min(targetWindow, largestOdd(numel(indices)));
        if window >= 5
            data(indices, column) = smoothdata(data(indices, column), "sgolay", window);
        end
    end
end
end

function window = automaticSmoothingWindow(pointCount, fraction)
window = max(5, round(pointCount * fraction));
if mod(window, 2) == 0
    window = window + 1;
end
window = min(window, largestOdd(pointCount));
end

function value = largestOdd(value)
value = floor(value);
if mod(value, 2) == 0
    value = value - 1;
end
end

function force = clampPureForces(force, loads, roadGripScale, roadMuLimit)
for col = 1:size(force, 2)
    fz = max(loads(min(col, numel(loads))), 0);
    if fz <= 0 || roadGripScale <= 0 || roadMuLimit <= 0
        force(:, col) = 0;
    elseif isfinite(roadMuLimit)
        limit = roadMuLimit * fz;
        mask = isfinite(force(:, col)) & abs(force(:, col)) > limit;
        force(mask, col) = sign(force(mask, col)) .* limit;
    end
end
end

function [fx, fy] = clampCombinedForces(fx, fy, fz, roadGripScale, roadMuLimit)
fz = max(fz, 0);
if fz <= 0 || roadGripScale <= 0 || roadMuLimit <= 0
    fx(:) = 0;
    fy(:) = 0;
    return
end
if isfinite(roadMuLimit)
    limit = roadMuLimit * fz;
    mag = hypot(fx, fy);
    exceed = isfinite(mag) & mag > limit & mag > 0;
    scale = ones(size(mag));
    scale(exceed) = limit ./ mag(exceed);
    fx = fx .* scale;
    fy = fy .* scale;
end
end

function mu = computeNormalizedForce(force, normalLoads)
mu = NaN(size(force));
for col = 1:size(force, 2)
    if normalLoads(col) > 0
        mu(:, col) = force(:, col) ./ normalLoads(col);
    end
end
end

function characteristics = summarizePureSlip(kappa, alphaRad, normalLoads, forceX, forceY)
loadCount = numel(normalLoads);
peakFx = NaN(loadCount, 1);
peakFy = NaN(loadCount, 1);
peakMuX = NaN(loadCount, 1);
peakMuY = NaN(loadCount, 1);
peakKappa = NaN(loadCount, 1);
peakAlphaDeg = NaN(loadCount, 1);
longitudinalStiffness = NaN(loadCount, 1);
corneringStiffness = NaN(loadCount, 1);
for index = 1:loadCount
    [peakFx(index), peakKappa(index)] = peakWithLocation(forceX(:, index), kappa);
    [peakFy(index), peakAlpha] = peakWithLocation(forceY(:, index), alphaRad);
    peakAlphaDeg(index) = rad2deg(peakAlpha);
    if normalLoads(index) > 0
        peakMuX(index) = peakFx(index) / normalLoads(index);
        peakMuY(index) = peakFy(index) / normalLoads(index);
    end
    longitudinalStiffness(index) = estimateSlope(kappa, forceX(:, index), 0.02);
    corneringStiffness(index) = -estimateSlope(alphaRad, forceY(:, index), deg2rad(1.5));
end
characteristics = table(normalLoads(:), peakFx, peakFy, peakMuX, peakMuY, ...
    peakKappa, peakAlphaDeg, longitudinalStiffness, corneringStiffness, ...
    VariableNames = ["NormalLoad_N", "PeakAbsFx_N", "PeakAbsFy_N", ...
    "PeakMuX", "PeakMuY", "SlipRatioAtPeakFx", "SlipAngleAtPeakFy_deg", ...
    "LongitudinalStiffness_N", "CorneringStiffness_N_per_rad"]);
end

function [peakValue, location] = peakWithLocation(force, coordinate)
valid = isfinite(force) & isfinite(coordinate);
if ~any(valid)
    peakValue = NaN;
    location = NaN;
    return
end
validIndices = find(valid);
[peakValue, localIndex] = max(abs(force(valid)));
location = coordinate(validIndices(localIndex));
end

function slope = estimateSlope(x, y, halfWidth)
valid = isfinite(x) & isfinite(y) & abs(x) <= halfWidth;
if nnz(valid) < 3
    slope = NaN;
    return
end
coefficients = polyfit(x(valid), y(valid), 1);
slope = coefficients(1);
end

function rel = evaluateRelaxationStep(profile, model, relaxation, operatingLoad, ...
        camberDeg, roadGripScale, roadMuLimit, transportSpeedMps, capabilities)
if ~capabilities.SupportsRelaxation
    rel = struct("Available", false, "Note", "");
    return
end
count = 121;
loadClamped = min(max(operatingLoad, relaxation.NormalLoadN(1)), relaxation.NormalLoadN(end));
sigmaX = interp1(relaxation.NormalLoadN, relaxation.SigmaXM, loadClamped);
sigmaY = interp1(relaxation.NormalLoadN, relaxation.SigmaYM, loadClamped);
speed = max(abs(transportSpeedMps), relaxation.MinimumSpeedMps);
timeS = linspace(0, max(0.5, 6 * max(sigmaX, sigmaY) / speed), count).';
kappa = 0.1 * (1 - exp(-timeS * speed / sigmaX));
alpha = deg2rad(3) * (1 - exp(-timeS * speed / sigmaY));
if model == "mf62"
    kappa(:) = 0.1;
    alpha(:) = deg2rad(3);
end
zero = zeros(count, 1);
camber = zero + deg2rad(camberDeg);
fz = zero + operatingLoad;
[fx, fy] = evaluateTireMF62(kappa, alpha, camber, fz, roadGripScale, roadMuLimit, profile);
[fxSteady, fySteady] = evaluateTireMF62(zero + 0.1, zero + deg2rad(3), ...
    camber, fz, roadGripScale, roadMuLimit, profile);
rel = struct( ...
    "Available", true, ...
    "TimeS", timeS, ...
    "Fx", fx, ...
    "Fy", fy, ...
    "FxSteady", fxSteady, ...
    "FySteady", fySteady, ...
    "SigmaXM", sigmaX, ...
    "SigmaYM", sigmaY, ...
    "EffectiveSpeedMps", speed, ...
    "TauXS", sigmaX / speed, ...
    "TauYS", sigmaY / speed, ...
    "LoadN", operatingLoad, ...
    "CamberDeg", camberDeg, ...
    "Note", sprintf('sigma_x = %.4f m（tau_x = %.3f s），sigma_y = %.4f m（tau_y = %.3f s）；有效输运速度 %.2f m/s。', ...
        sigmaX, sigmaX / speed, sigmaY, sigmaY / speed, speed));
end

function coverage = extractMapCoverage(profile)
coverage = struct("Available", false);
if ~isfield(profile, "Map") || ~isfield(profile.Map, "Points") || isempty(profile.Map.Points)
    return
end
points = double(profile.Map.Points);
forces = double(profile.Map.Forces);
valid = all(isfinite(points), 2) & all(isfinite(forces), 2) & points(:, 4) > 0;
if ~any(valid)
    return
end
points = points(valid, :);
forces = forces(valid, :);
normalLoad = points(:, 4);
coverage = struct( ...
    "Available", true, ...
    "AlphaDeg", rad2deg(points(:, 2)), ...
    "CamberDeg", rad2deg(points(:, 3)), ...
    "NormalLoadN", normalLoad, ...
    "PressureKPa", points(:, 5) ./ 1000, ...
    "LateralCoefficient", forces(:, 2) ./ normalLoad, ...
    "Fx", forces(:, 1), ...
    "Fy", forces(:, 2));
end

function chartSpecs = buildChartSpecs(capabilities)
if capabilities.LayoutMode == "ttc_lateral_map"
    keys = [ ...
        "pure_lateral"
        "lateral_load_sensitivity"
        "camber_influence"
        "peak_lateral_friction"
        "map_slip_load"
        "map_slip_camber"
        "map_lateral_samples"
        "map_force_samples"];
    titles = [ ...
        "纯侧向力"
        "侧向载荷敏感"
        "外倾角影响"
        "峰值侧向附着"
        "滑移-载荷覆盖"
        "滑移-外倾覆盖"
        "侧向力样本覆盖"
        "图谱力样本分布"];
else
    keys = [ ...
        "pure_longitudinal"
        "pure_lateral"
        "longitudinal_load_sensitivity"
        "lateral_load_sensitivity"
        "camber_influence"
        "peak_friction_load"
        "combined_longitudinal"
        "combined_lateral"
        "force_plane"
        "resultant_contour"];
    titles = [ ...
        "纯纵向力"
        "纯侧向力"
        "纵向载荷敏感"
        "侧向载荷敏感"
        "外倾角影响"
        "峰值附着-载荷"
        "联合纵向力"
        "联合侧向力"
        "Fx-Fy力平面"
        "合力系数云图"];
    if capabilities.SupportsRelaxation
        keys(end + 1) = "relaxation_step";
        titles(end + 1) = "松弛阶跃响应";
    end
end
chartSpecs = struct("Key", cellstr(keys), "Title", cellstr(titles));
end

function note = buildSummaryNote(model, capabilities, relaxationResult, outOfDomainPercent, autoSmooth, pointCount, smoothingFraction)
parts = strings(0, 1);
if model == "ttc_map"
    parts(end + 1) = sprintf('TTC 查询超出数据域比例：%.1f%%（局部超域点已剔除或边界截断）。', outOfDomainPercent);
    parts(end + 1) = capabilities.Notes;
elseif model == "mf62_relaxation"
    parts(end + 1) = "MF62 松弛模型的稳态特性与 MF62 一致；“松弛阶跃响应”标签展示一阶有效滑移瞬态。";
end
if relaxationResult.Available
    parts(end + 1) = relaxationResult.Note;
end
if autoSmooth
    parts(end + 1) = sprintf('已启用 Savitzky-Golay 自动平滑（%d 点）。', ...
        automaticSmoothingWindow(pointCount, smoothingFraction));
else
    parts(end + 1) = "未启用曲线平滑（原始模型输出）。";
end
note = strjoin(parts, " ");
end
