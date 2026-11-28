%RUNLAPTIMEPARAMETERSWEEP 并行执行单参数或双参数准静态圈速扫描。
%   该文件是脚本，可点击“运行”或执行 run('runLapTimeParameterSweep.m')。
%   脚本读取 data/VehicleData.sldd 当前整车参数，生成选定赛道，并用 parfor
%   计算所有参数组合；结束后工作区保留 results、scanConfig 和 scanSummary。
%   每个完成工况按以下格式输出：
%
%       current/total-parameter1-value1-parameter2-value2-eventTime
%
%   results 为结构体数组；失败工况仍会保留，Success=false，错误原因写入
%   FailureReason。可保存 MAT、CSV 和汇总图到
%   results/quasi_static/parameter_sweep/<event>。
%   用户配置说明：
%   1) scanMode 可选 "single" 或 "double"；eventName 可选 acceleration、
%      skidpad、autocross、fsg2026，也接受“直线加速”“八字绕环”“高速避障”。
%   2) parameter1Path/parameter2Path 为 QuasiStatic 规范化字段。常用字段包括
%      Aero.CdA、Aero.ClAFront、Aero.ClARear、Vehicle.Mass、
%      Powertrain.MotorTorqueLimit、Battery.PowerLimitDrive；同时设置对应 Unit。
%   3) Start/Stop/Step 按 MATLAB 的 Start:Step:Stop 生成扫描点；单参数扫描时
%      parameter2 配置不参与计算。
%   4) GGV 分辨率字段以 ggv 开头；TireModel、VehicleDynamicsModel、
%      allocationMode 选择轮胎、车辆动力学和分配算法。
%   5) showSummaryPlot 控制汇总图，saveResults 控制保存，storeCaseDetails
%      控制是否在每个工况中保留精简 GGV 与速度剖面。

scanMode = "double";                 % "single" or "double"
eventName = "acceleration";             % acceleration | skidpad | autocross | fsg2026

parameter1Path = "Vehicle.Mass";         % Parameter 1 path; see examples above
parameter1Unit = "kg";
parameter1Start = 280;              % Parameter 1 lower bound
parameter1Stop = 320;               % Parameter 1 upper bound
parameter1Step = 1;               % Parameter 1 step

parameter2Path = "Powertrain.GearRatio";    % Used only when scanMode = "double"
parameter2Unit = "1";
parameter2Start = 11;              % Parameter 2 lower bound
parameter2Stop = 15;               % Parameter 2 upper bound
parameter2Step = 0.5;               % Parameter 2 step

% The ranges above are provisional design-study ranges, not measured
% vehicle data. Replace them with the range justified by your test/CAD data.

% Base GGV resolution. Each case also samples its exact motor-speed
% boundary and the right-hand side of that boundary.
ggvSpeedMax = 40;                    % m/s
ggvSpeedStep = 1;                    % m/s
ggvLateralPointCount = 9;
ggvEnvelopePointCount = 24;
ggvEnvelopeLoadPointCount = 81;
ggvMaxBisectionIterations = 16;
ggvMaxLateralAcceleration = 20;
ggvMaxLongitudinalAcceleration = 20;
ggvLongitudinalBracketPointCount = 33;
ggvMaxSearchExpansionCount = 3;
tireModel = "MF62";
vehicleDynamicsModel = "7DOF";       % "7DOF" or "10DOF"
allocationMode = "FAST";             % "FAST" for scans, "LP" for validation

showSummaryPlot = true;
summaryFigureVisible = "on";
saveResults = true;
storeCaseDetails = true;             % Store compact GGV and speed profile per case

% GUI launches provide a validated override struct and a client-side
% progress callback. Direct script execution keeps the defaults above.
guiProgressCallback = [];
hasGuiConfig = exist("FSAE_GUI_SWEEP_CONFIG", "var") == 1;
if hasGuiConfig
    guiConfig = FSAE_GUI_SWEEP_CONFIG;
    clear FSAE_GUI_SWEEP_CONFIG
end
if exist("FSAE_GUI_SWEEP_PROGRESS", "var") == 1
    if isa(FSAE_GUI_SWEEP_PROGRESS, "function_handle")
        guiProgressCallback = FSAE_GUI_SWEEP_PROGRESS;
    end
    clear FSAE_GUI_SWEEP_PROGRESS
end
if hasGuiConfig
    requiredFields = [ ...
        "ScanMode", "EventName", ...
        "Parameter1Path", "Parameter1Unit", ...
        "Parameter1Start", "Parameter1Stop", "Parameter1Step", ...
        "Parameter2Path", "Parameter2Unit", ...
        "Parameter2Start", "Parameter2Stop", "Parameter2Step", ...
        "ShowSummaryPlot", "SaveResults", "StoreCaseDetails"];
    assert(all(isfield(guiConfig, cellstr(requiredFields))), ...
        "FSAE:QuasiStatic:GuiSweepContract", ...
        "GUI parameter sweep configuration is incomplete.");
    scanMode = lower(string(guiConfig.ScanMode));
    eventName = lower(string(guiConfig.EventName));
    parameter1Path = string(guiConfig.Parameter1Path);
    parameter1Unit = string(guiConfig.Parameter1Unit);
    parameter1Start = double(guiConfig.Parameter1Start);
    parameter1Stop = double(guiConfig.Parameter1Stop);
    parameter1Step = double(guiConfig.Parameter1Step);
    parameter2Path = string(guiConfig.Parameter2Path);
    parameter2Unit = string(guiConfig.Parameter2Unit);
    parameter2Start = double(guiConfig.Parameter2Start);
    parameter2Stop = double(guiConfig.Parameter2Stop);
    parameter2Step = double(guiConfig.Parameter2Step);
    showSummaryPlot = logical(guiConfig.ShowSummaryPlot);
    if isfield(guiConfig, "FigureVisible")
        summaryFigureVisible = string(guiConfig.FigureVisible);
    end
    saveResults = logical(guiConfig.SaveResults);
    storeCaseDetails = logical(guiConfig.StoreCaseDetails);
end

projectRoot = string(fileparts(fileparts(fileparts(fileparts( ...
    mfilename("fullpath"))))));
addpath(fullfile(projectRoot, "scripts", "ggv"), "-begin");
addpath(fullfile(projectRoot, "scripts", "lap_time"), "-begin");
addpath(fullfile(projectRoot, "scripts", "tire"), "-begin");
addpath(fullfile(projectRoot, "scripts", "track"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Acceleration"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Skidpad"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Autocross"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "FSG2026"), "-begin");

parameters = readCurrentParameters(projectRoot);
clear getSelectedTireProfile evaluateTireMF62 evaluateTireMF62Vector
profile = getSelectedTireProfile();
validateScanMode(scanMode);
parameter1Values = makeScanValues(parameters, parameter1Path, ...
    parameter1Start, parameter1Stop, parameter1Step);

if scanMode == "double"
    assert(parameter1Path ~= parameter2Path, "FSAE:QuasiStatic:DuplicateScanPath", ...
        "Double-parameter scans require two different parameter paths.");
    parameter2Values = makeScanValues(parameters, parameter2Path, ...
        parameter2Start, parameter2Stop, parameter2Step);
else
    parameter2Path = "none";
    parameter2Unit = "1";
    parameter2Values = NaN;
end

% Validate all non-scanned required fields before starting workers. The
% first values are only used for this check; every worker rebuilds its own
% normalized config from raw dictionary parameters, including derived
% geometry such as CGToRearAxle.
nominalParameters = setParameter(parameters, parameter1Path, parameter1Values(1));
if scanMode == "double"
    nominalParameters = setParameter(nominalParameters, ...
        parameter2Path, parameter2Values(1));
end
createQuasiStaticConfiguration(nominalParameters, ...
    TireProfile = profile, TireModel = tireModel, ...
    DynamicsModel = vehicleDynamicsModel, ...
    AllocationMode = allocationMode, ...
    EnvelopePointCount = ggvEnvelopePointCount);

[track, profileOptions, eventName] = createEventTrack(eventName);
speedGrid = createSweepValues(0.0, ggvSpeedMax, ggvSpeedStep);
assert(numel(speedGrid) >= 2, ...
    "FSAE:QuasiStatic:InvalidSweepSpeedGrid", ...
    "The sweep speed grid must contain at least two points.");
ggvOptions = struct( ...
    "SpeedGrid", speedGrid, ...
    "LateralPointCount", ggvLateralPointCount, ...
    "EnvelopePointCount", ggvEnvelopePointCount, ...
    "EnvelopeLoadPointCount", ggvEnvelopeLoadPointCount, ...
    "MaxBisectionIterations", ggvMaxBisectionIterations, ...
    "MaxLateralAcceleration", ggvMaxLateralAcceleration, ...
    "MaxLongitudinalAcceleration", ggvMaxLongitudinalAcceleration, ...
    "LongitudinalBracketPointCount", ggvLongitudinalBracketPointCount, ...
    "MaxSearchExpansionCount", ggvMaxSearchExpansionCount, ...
    "TireModel", tireModel, ...
    "DynamicsModel", vehicleDynamicsModel, ...
    "AllocationMode", allocationMode);
runMetadata = makeRunMetadata(eventName);
runMetadata.Provenance = createSimulationProvenance(struct("Track", track), ...
    struct("BaseParameters", parameters, "TireProfile", profile), ...
    struct("GGVOptions", ggvOptions, "ProfileOptions", profileOptions, ...
        "Parameter1Path", parameter1Path, "Parameter1Values", parameter1Values, ...
        "Parameter2Path", parameter2Path, "Parameter2Values", parameter2Values));

if scanMode == "single"
    totalCount = numel(parameter1Values);
else
    totalCount = numel(parameter1Values) * numel(parameter2Values);
end

pool = gcp("nocreate");
if isempty(pool)
    pool = parpool("local");
else
    wait(parfevalOnAll(pool, @clear, 0, ...
        "getSelectedTireProfile", "evaluateTireMF62", "evaluateTireMF62Vector"));
end

sharedLookup = struct();
if upper(string(tireModel)) == "MF62"
    baseConfig = createQuasiStaticConfiguration(parameters, ...
        TireProfile = profile, TireModel = ggvOptions.TireModel, ...
        DynamicsModel = ggvOptions.DynamicsModel, ...
        AllocationMode = ggvOptions.AllocationMode, ...
        EnvelopePointCount = ggvOptions.EnvelopePointCount);
    maxLoadUpper = estimateSweepNormalLoadUpper(baseConfig, parameters, ...
        parameter1Path, parameter1Values, parameter2Path, parameter2Values, ...
        scanMode, speedGrid);
    sharedLookup = buildTireEnvelopeLookup(baseConfig, ...
        SpeedGrid = speedGrid, ...
        LoadPointCount = ggvOptions.EnvelopeLoadPointCount, ...
        NormalLoadUpper = maxLoadUpper, ...
        UseParallel = true);
end
sharedLookupConst = parallel.pool.Constant(sharedLookup);

results = repmat(emptySweepResult(), totalCount, 1);
progressQueue = parallel.pool.DataQueue;
dispatchSweepProgress(struct("Reset", true, "Total", totalCount), ...
    guiProgressCallback);
afterEach(progressQueue, ...
    @(message) dispatchSweepProgress(message, guiProgressCallback));

fprintf("Starting %d parallel %s-scan cases for %s.\n", ...
    totalCount, scanMode, eventName);
parfor caseIndex = 1:totalCount
    index1 = mod(caseIndex - 1, numel(parameter1Values)) + 1;
    if scanMode == "double"
        index2 = floor((caseIndex - 1) / numel(parameter1Values)) + 1;
        value2 = parameter2Values(index2); %#ok<PFBNS>
    else
        value2 = NaN;
    end
    value1 = parameter1Values(index1);
    caseSpec = struct( ...
        "Index", caseIndex, ...
        "Parameter1Path", parameter1Path, "Parameter1Unit", parameter1Unit, ...
        "Value1", value1, ...
        "Parameter2Path", parameter2Path, "Parameter2Unit", parameter2Unit, ...
        "Value2", value2, ...
        "ScanMode", scanMode, "EventName", eventName, ...
        "ProfileOptions", profileOptions, ...
        "StoreCaseDetails", storeCaseDetails);
    caseResult = runOneCase(parameters, profile, track, caseSpec, ggvOptions, ...
        sharedLookupConst.Value);
    results(caseIndex) = caseResult;
    send(progressQueue, struct( ...
        "Parameter1", parameter1Path, "Value1", value1, ...
        "Parameter2", parameter2Path, "Value2", value2, ...
        "LapTime", caseResult.LapTime));
end

% DataQueue callbacks are client-side. MATLAB drains the queue as parfor
% completes; drawnow services any final callback before plotting/saving.
drawnow;

success = [results.Success];
fprintf("Lap-time sweep complete: %d/%d successful.\n", nnz(success), totalCount);
dispatchSweepProgress(struct( ...
    "Complete", true, "Total", totalCount, ...
    "SuccessCount", nnz(success), ...
    "FailureCount", totalCount - nnz(success)), guiProgressCallback);
scanSummary = summarizeSweepResults(results);
if scanSummary.SuccessCount > 0
    fprintf("Best case: index %d, %s=%.6g, %s=%.6g, event time=%.6f s.\n", ...
        scanSummary.BestIndex, parameter1Path, ...
        scanSummary.BestParameter1Value, parameter2Path, ...
        scanSummary.BestParameter2Value, scanSummary.BestLapTime);
end

outputFolder = fullfile(projectRoot, "results", "quasi_static", ...
    "parameter_sweep", lower(eventName));
if saveResults && ~isfolder(outputFolder)
    mkdir(outputFolder);
end
runStem = makeSimulationResultFileStem("QuasiStaticSweep", track, eventName);

scanConfig = struct( ...
    "Mode", scanMode, "Event", eventName, ...
    "Parameter1", parameter1Path, "Parameter1Unit", parameter1Unit, ...
    "Parameter1Values", parameter1Values, ...
    "Parameter2", parameter2Path, "Parameter2Unit", parameter2Unit, ...
    "Parameter2Values", parameter2Values, ...
    "GGVOptions", ggvOptions, ...
    "ProfileOptions", profileOptions, ...
    "TrackMetadata", makeTrackMetadata(track), ...
    "TireProfileName", string(profile.Name), ...
    "TireProfileValidity", profile.Validity, ...
    "StoreCaseDetails", storeCaseDetails, ...
    "RunStem", runStem);
if showSummaryPlot
    summaryFigure = plotSweepSummary(results, parameter1Values, parameter2Values, ...
        parameter1Path, parameter2Path, scanMode, eventName, summaryFigureVisible);
    if saveResults
        figurePath = fullfile(outputFolder, runStem + ".fig");
        savefig(summaryFigure, figurePath);
        fprintf("Sweep figure: %s\n", figurePath);
    end
end
if saveResults
    outputPath = fullfile(outputFolder, runStem + ".mat");
    csvPath = fullfile(outputFolder, runStem + ".csv");
    baseParameters = parameters;
    tireProfile = profile;
    save(char(outputPath), "results", "scanConfig", "baseParameters", ...
        "tireProfile", "runMetadata", "scanSummary", "-v7.3");
    resultTable = sweepResultsTable(results);
    writetable(resultTable, csvPath);
    fprintf("Sweep results: %s\n", outputPath);
    fprintf("Sweep table: %s\n", csvPath);
end

function progress = dispatchSweepProgress(message, callback)
persistent completedCount totalCountPersistent
if isfield(message, "Reset") && message.Reset
    completedCount = 0;
    totalCountPersistent = message.Total;
    progress = struct( ...
        "Reset", true, "Complete", false, ...
        "Completed", 0, "Total", totalCountPersistent, ...
        "Fraction", 0.0, "Parameter1", "", "Value1", NaN, ...
        "Parameter2", "none", "Value2", NaN, "LapTime", NaN, ...
        "SuccessCount", 0, "FailureCount", 0);
    notifySweepProgress(callback, progress);
    return
end
if isfield(message, "Complete") && message.Complete
    completedCount = totalCountPersistent;
    progress = struct( ...
        "Reset", false, "Complete", true, ...
        "Completed", completedCount, "Total", totalCountPersistent, ...
        "Fraction", 1.0, "Parameter1", "", "Value1", NaN, ...
        "Parameter2", "none", "Value2", NaN, "LapTime", NaN, ...
        "SuccessCount", message.SuccessCount, ...
        "FailureCount", message.FailureCount);
    notifySweepProgress(callback, progress);
    return
end
completedCount = completedCount + 1;
fprintf("%d/%d-%s-%.6g-%s-%.6g-%.6f\n", ...
    completedCount, totalCountPersistent, message.Parameter1, message.Value1, ...
    message.Parameter2, message.Value2, message.LapTime);
progress = struct( ...
    "Reset", false, "Complete", false, ...
    "Completed", completedCount, "Total", totalCountPersistent, ...
    "Fraction", completedCount / totalCountPersistent, ...
    "Parameter1", string(message.Parameter1), "Value1", message.Value1, ...
    "Parameter2", string(message.Parameter2), "Value2", message.Value2, ...
    "LapTime", message.LapTime, "SuccessCount", 0, "FailureCount", 0);
notifySweepProgress(callback, progress);
end

function notifySweepProgress(callback, progress)
if ~isempty(callback)
    callback(progress);
end
end

function result = runOneCase(parameters, profile, track, caseSpec, ggvOptions, sharedLookup)
if nargin < 6
    sharedLookup = struct();
end
result = emptySweepResult();
result.Index = caseSpec.Index;
result.Parameter1Name = caseSpec.Parameter1Path;
result.Parameter1Unit = caseSpec.Parameter1Unit;
result.Parameter1Value = caseSpec.Value1;
result.Parameter2Name = caseSpec.Parameter2Path;
result.Parameter2Unit = caseSpec.Parameter2Unit;
result.Parameter2Value = caseSpec.Value2;
try
    caseParameters = setParameter( ...
        parameters, caseSpec.Parameter1Path, caseSpec.Value1);
    sweptPaths = string(caseSpec.Parameter1Path);
    if caseSpec.ScanMode == "double"
        caseParameters = setParameter( ...
            caseParameters, caseSpec.Parameter2Path, caseSpec.Value2);
        sweptPaths(end + 1) = string(caseSpec.Parameter2Path);
    end
    caseParameters = synchronizeSweepAeroParameters( ...
        caseParameters, sweptPaths);
    config = createQuasiStaticConfiguration(caseParameters, ...
        TireProfile = profile, TireModel = ggvOptions.TireModel, ...
        DynamicsModel = ggvOptions.DynamicsModel, ...
        AllocationMode = ggvOptions.AllocationMode, ...
        EnvelopePointCount = ggvOptions.EnvelopePointCount);
    caseLookup = sharedLookup;
    if ~isempty(fieldnames(caseLookup))
        caseMaxSpeed = max(ggvOptions.SpeedGrid);
        q = 0.5 * config.Environment.AirDensity * caseMaxSpeed^2;
        neededLoad = 1.25 * (config.Vehicle.Mass * config.Solver.Gravity + ...
            q * (config.Aero.ClAFront + config.Aero.ClARear));
        if ~isfield(caseLookup, "NormalLoadUpper") || ...
                caseLookup.NormalLoadUpper < neededLoad
            caseLookup = struct();
        end
    end
    ggv = generateGGV(config, ...
        SpeedGrid = ggvOptions.SpeedGrid, ...
        LateralPointCount = ggvOptions.LateralPointCount, ...
        MaxLateralAcceleration = ggvOptions.MaxLateralAcceleration, ...
        MaxLongitudinalAcceleration = ggvOptions.MaxLongitudinalAcceleration, ...
        MaxBisectionIterations = ggvOptions.MaxBisectionIterations, ...
        LongitudinalBracketPointCount = ...
            ggvOptions.LongitudinalBracketPointCount, ...
        MaxSearchExpansionCount = ggvOptions.MaxSearchExpansionCount, ...
        EnvelopeLoadPointCount = ggvOptions.EnvelopeLoadPointCount, ...
        AllocationMode = ggvOptions.AllocationMode, ...
        TireEnvelopeLookup = caseLookup);
    if caseSpec.StoreCaseDetails
        result.GGV = compactGGV(ggv);
    end
    result.SearchLimitReached = ggv.Diagnostics.SearchLimitReached;
    result.InvalidGGVPointCount = ggv.Diagnostics.InvalidPointCount;
    if result.SearchLimitReached
        result.FailureReason = ...
            "GGV search reached an acceleration limit before finding a physical boundary.";
        return
    end
    if result.InvalidGGVPointCount > 0
        result.FailureReason = sprintf( ...
            "GGV contains %d infeasible boundary points.", ...
            result.InvalidGGVPointCount);
        return
    end

    profileOptions = caseSpec.ProfileOptions;
    speedProfile = calculateSpeedProfile(track, ggv, ...
        UseReferenceSpeed = profileOptions.UseReferenceSpeed, ...
        InitialSpeed = profileOptions.InitialSpeed, ...
        FinalSpeed = profileOptions.FinalSpeed, ...
        PassCount = profileOptions.PassCount, ...
        MinimumSpeed = profileOptions.MinimumSpeed, ...
        MaximumSpeed = profileOptions.MaximumSpeed);
    if caseSpec.StoreCaseDetails
        result.SpeedProfile = speedProfile;
    end
    metric = calculateEventMetric(caseSpec.EventName, speedProfile, track);
    result.MetricName = metric.Name;
    result.LapTime = metric.Time;
    result.FullCourseTime = speedProfile.LapTime;
    result.RightTimedLap = metric.RightTimedLap;
    result.LeftTimedLap = metric.LeftTimedLap;
    result.Distance = metric.Distance;
    result.Success = metric.IsValid && isfinite(result.LapTime) && ...
        result.LapTime > 0.0;
    if ~result.Success
        result.FailureReason = metric.FailureReason;
    end
catch exception
    result.FailureReason = string(exception.identifier) + ": " + string(exception.message);
end
end

function [track, profileOptions, canonicalEvent] = createEventTrack(eventName)
eventKey = lower(strtrim(string(eventName)));
switch eventKey
    case {"acceleration", "linearacceleration", "直线加速"}
        canonicalEvent = "acceleration";
        scenario = createPathTrackingAccelerationScenario(TargetSpeed = 30.0, SampleDistance = 0.5);
        profileOptions = struct( ...
            "UseReferenceSpeed", false, "InitialSpeed", 0.0, ...
            "FinalSpeed", Inf, "PassCount", 4, "MinimumSpeed", 0.0, ...
            "MaximumSpeed", Inf);
    case {"skidpad", "figureeight", "八字绕环"}
        canonicalEvent = "skidpad";
        scenario = createPathTrackingSkidpadScenario(TargetSpeed = 8.0, SampleDistance = 0.2);
        profileOptions = struct( ...
            "UseReferenceSpeed", false, "InitialSpeed", 0.0, ...
            "FinalSpeed", 0.0, "PassCount", 4, "MinimumSpeed", 0.0, ...
            "MaximumSpeed", Inf);
    case {"autocross", "高速避障"}
        canonicalEvent = "autocross";
        scenario = createPathTrackingAutocrossScenario(TargetSpeed = 12.0, SampleDistance = 0.5);
        profileOptions = struct( ...
            "UseReferenceSpeed", false, "InitialSpeed", 0.0, ...
            "FinalSpeed", 0.0, "PassCount", 4, "MinimumSpeed", 0.0, ...
            "MaximumSpeed", Inf);
    case "fsg2026"
        canonicalEvent = "fsg2026";
        scenario = createPathTrackingFSG2026Scenario(SampleDistance = 0.5);
        profileOptions = struct( ...
            "UseReferenceSpeed", false, "InitialSpeed", 0.0, ...
            "FinalSpeed", 0.0, "PassCount", 4, "MinimumSpeed", 0.0, ...
            "MaximumSpeed", Inf);
    otherwise
        error("FSAE:QuasiStatic:UnknownLapTimeEvent", ...
            "eventName must be acceleration, skidpad, autocross or fsg2026.");
end
track = scenario.Track;
end

function values = makeScanValues(parameters, path, startValue, stopValue, stepValue)
currentValue = getParameter(parameters, path);
assert(isscalar(currentValue) && isnumeric(currentValue) && isreal(currentValue), ...
    "FSAE:QuasiStatic:InvalidScanPath", ...
    "Scan path %s must resolve to a real numeric scalar.", path);
values = createSweepValues(startValue, stopValue, stepValue);
end

function validateScanMode(scanMode)
assert(any(scanMode == ["single", "double"]), "FSAE:QuasiStatic:ScanMode", ...
    "scanMode must be single or double.");
end

function value = getParameter(parameters, path)
parts = split(string(path), ".");
cursor = parameters;
for index = 1:numel(parts)
    assert(isstruct(cursor) && isfield(cursor, char(parts(index))), ...
        "FSAE:QuasiStatic:UnknownScanPath", "Unknown scan path: %s", path);
    cursor = cursor.(char(parts(index)));
end
if isstruct(cursor) && isfield(cursor, "Value")
    cursor = cursor.Value;
end
value = cursor;
end

function parameters = setParameter(parameters, path, value)
parts = split(string(path), ".");
assert(numel(parts) >= 2, "FSAE:QuasiStatic:ScanPath", ...
    "Scan path must contain a group and field, for example Aero.CdA.");
topName = char(parts(1));
assert(isfield(parameters, topName), "FSAE:QuasiStatic:UnknownScanPath", ...
    "Unknown scan group: %s", path);
parameters.(topName) = setParameterPart( ...
    parameters.(topName), parts(2:end), value, path);
end

function parameters = synchronizeSweepAeroParameters(parameters, sweptPaths)
if ~isfield(parameters, "Aero") || ~isstruct(parameters.Aero)
    return
end
aero = parameters.Aero;
hasDesignTable = isfield(aero, "ClADesignYaw0") || isfield(aero, "ClADesignYaw");
if ~hasDesignTable
    return
end
[legacyAxleSweep, ~] = validateAeroSweepPaths(sweptPaths);
if legacyAxleSweep
    clAFront = double(getParameter(parameters, "Aero.ClAFront"));
    clARear = double(getParameter(parameters, "Aero.ClARear"));
    validateattributes(clAFront, {'double'}, {'scalar', 'finite', 'nonnegative'});
    validateattributes(clARear, {'double'}, {'scalar', 'finite', 'nonnegative'});
    if isfield(aero, "ClADesignYaw0")
        designZero = double(getParameter(parameters, "Aero.ClADesignYaw0"));
    else
        designVector = double(getParameter(parameters, "Aero.ClADesignYaw"));
        designZero = designVector(1);
    end
    assert(isfinite(designZero) && designZero > 0, ...
        "FSAE:QuasiStatic:YawGridSize", ...
        "Design CLA at zero yaw must be positive when sweeping axle CLA.");
    total = clAFront + clARear;
    parameters = setParameter(parameters, "Aero.ClAScale", total / designZero);
    if total > 0
        parameters = setParameter(parameters, ...
            "Aero.DownforceBalanceFront", clAFront / total);
    end
end
end

function cursor = setParameterPart(cursor, parts, value, fullPath)
fieldName = char(parts(1));
assert(isstruct(cursor) && isfield(cursor, fieldName), ...
    "FSAE:QuasiStatic:UnknownScanPath", "Unknown scan path: %s", fullPath);
if numel(parts) > 1
    cursor.(fieldName) = setParameterPart( ...
        cursor.(fieldName), parts(2:end), value, fullPath);
    return
end
current = cursor.(fieldName);
if isstruct(current) && isfield(current, "Value")
    current.Value = value;
    cursor.(fieldName) = current;
else
    cursor.(fieldName) = value;
end
end

function result = emptySweepResult()
result = struct( ...
    "Index", 0, ...
    "Parameter1Name", "", "Parameter1Unit", "", "Parameter1Value", NaN, ...
    "Parameter2Name", "", "Parameter2Unit", "", "Parameter2Value", NaN, ...
    "MetricName", "", "LapTime", NaN, "FullCourseTime", NaN, ...
    "RightTimedLap", NaN, "LeftTimedLap", NaN, ...
    "Distance", NaN, "Success", false, ...
    "SearchLimitReached", false, "InvalidGGVPointCount", 0, ...
    "FailureReason", "", "GGV", struct(), "SpeedProfile", struct());
end

function summary = summarizeSweepResults(results)
success = [results.Success];
summary = struct( ...
    "TotalCount", numel(results), ...
    "SuccessCount", nnz(success), ...
    "FailureCount", nnz(~success), ...
    "BestIndex", NaN, ...
    "BestLapTime", NaN, ...
    "BestParameter1Value", NaN, ...
    "BestParameter2Value", NaN);
if ~any(success)
    return
end
successfulIndices = find(success);
[bestLapTime, bestOffset] = min([results(successfulIndices).LapTime]);
bestIndex = successfulIndices(bestOffset);
summary.BestIndex = results(bestIndex).Index;
summary.BestLapTime = bestLapTime;
summary.BestParameter1Value = results(bestIndex).Parameter1Value;
summary.BestParameter2Value = results(bestIndex).Parameter2Value;
end

function resultTable = sweepResultsTable(results)
scalarResults = rmfield(results, {'GGV', 'SpeedProfile'});
resultTable = struct2table(scalarResults);
end

function figureHandle = plotSweepSummary(results, parameter1Values, parameter2Values, ...
        parameter1Path, parameter2Path, scanMode, eventName, figureVisible)
success = [results.Success];
lapTimes = [results.LapTime];
lapTimes(~success) = NaN;
figureHandle = figure("Color", "white", "Visible", figureVisible);
if scanMode == "single"
    plot(parameter1Values, lapTimes, "-o", "LineWidth", 1.2);
    grid on;
    xlabel(parameter1Path);
    ylabel("Event metric time (s)");
else
    lapMatrix = NaN(numel(parameter2Values), numel(parameter1Values));
    for index = 1:numel(results)
        i1 = find(parameter1Values == results(index).Parameter1Value, 1);
        i2 = find(parameter2Values == results(index).Parameter2Value, 1);
        if ~isempty(i1) && ~isempty(i2) && success(index)
            lapMatrix(i2, i1) = lapTimes(index);
        end
    end
    imagesc(parameter1Values, parameter2Values, lapMatrix);
    set(gca, "YDir", "normal");
    colorbar;
    xlabel(parameter1Path);
    ylabel(parameter2Path);
end
title("Parallel lap-time sweep: " + string(eventName));
drawnow;
end

function parameters = readCurrentParameters(projectRoot)
dictionaryPath = fullfile(projectRoot, "data", "VehicleData.sldd");
assert(isfile(dictionaryPath), "FSAE:QuasiStatic:MissingDictionary", ...
    "VehicleData.sldd was not found: %s", dictionaryPath);
dictionary = Simulink.data.dictionary.open(dictionaryPath);
cleanup = onCleanup(@() close(dictionary));
designData = getSection(dictionary, "Design Data");
groupNames = ["Vehicle", "Tire", "Aero", "Powertrain", "Battery", "Brake"];
parameters = struct();
for groupName = groupNames
    parameters.(char(groupName)) = getValue( ...
        getEntry(designData, char(groupName)));
end
try
    parameters.Vehicle10DOFSuspension = getValue( ...
        getEntry(designData, "Vehicle10DOFSuspension"));
catch exception
    if ~(contains(exception.identifier, "EntryNotFound") || ...
            contains(exception.message, "does not exist", IgnoreCase = true))
        rethrow(exception)
    end
end
if ~isfield(parameters, "Brake") || ~isstruct(parameters.Brake)
    parameters.Brake = struct();
end
if ~isfield(parameters.Brake, "MaxTotalForce")
    parameters.Brake.MaxTotalForce = NaN;
end
end

function compact = compactGGV(ggv)
compact = ggv;
if isfield(compact, "Config")
    compact = rmfield(compact, "Config");
end
end

function maxLoadUpper = estimateSweepNormalLoadUpper(baseConfig, ~, ...
        path1, values1, path2, values2, scanMode, speedGrid)
maxMass = baseConfig.Vehicle.Mass;
maxClA = baseConfig.Aero.ClAFront + baseConfig.Aero.ClARear;
designZero = maxClA;
if isfield(baseConfig.Aero, "ClADesignYaw") && ~isempty(baseConfig.Aero.ClADesignYaw)
    designZero = max(baseConfig.Aero.ClADesignYaw);
end
maxScale = 1.0;
if isfield(baseConfig.Aero, "ClAScale")
    maxScale = baseConfig.Aero.ClAScale;
end
sweeps = {string(path1), values1};
if scanMode == "double"
    sweeps(end + 1, :) = {string(path2), values2};
end
maxFront = baseConfig.Aero.ClAFront;
maxRear = baseConfig.Aero.ClARear;
for k = 1:size(sweeps, 1)
    p = sweeps{k, 1};
    v = double(sweeps{k, 2});
    vMax = max(v(isfinite(v)));
    if isempty(vMax), continue; end
    if p == "Vehicle.Mass"
        maxMass = max(maxMass, vMax);
    elseif p == "Aero.ClAFront"
        maxFront = max(maxFront, vMax);
    elseif p == "Aero.ClARear"
        maxRear = max(maxRear, vMax);
    elseif p == "Aero.ClAScale"
        maxScale = max(maxScale, vMax);
    elseif any(p == ["Aero.ClADesignYaw0", "Aero.ClADesignYaw5", "Aero.ClADesignYaw10"])
        designZero = max(designZero, vMax);
    end
end
maxClA = max([maxClA, maxFront + maxRear, designZero * maxScale]);
qMax = 0.5 * baseConfig.Environment.AirDensity * max(speedGrid)^2;
totalWeight = maxMass * baseConfig.Solver.Gravity;
maxLoadUpper = max(1500.0, 1.5 * (totalWeight + qMax * maxClA));
end

function metadata = makeTrackMetadata(track)
metadata = struct( ...
    "Name", string(track.Name), ...
    "IsClosed", logical(track.IsClosed), ...
    "Length", double(track.Length), ...
    "SampleDistance", double(track.SampleDistance), ...
    "SampleCount", numel(track.Curvature));
if isfield(track, "RuleSource")
    metadata.RuleSource = string(track.RuleSource);
end
end

function metadata = makeRunMetadata(eventName)
projectRoot = string(fileparts(fileparts(fileparts(fileparts( ...
    mfilename("fullpath"))))));
[commitStatus, commitText] = system( ...
    sprintf('git -C "%s" rev-parse HEAD', projectRoot));
[statusCode, statusText] = system( ...
    sprintf('git -C "%s" status --porcelain', projectRoot));
if commitStatus == 0
    gitCommit = strip(string(commitText));
else
    gitCommit = "UNAVAILABLE";
end
metadata = struct( ...
    "MATLABVersion", string(version), ...
    "MATLABRelease", string(version("-release")), ...
    "GitCommit", gitCommit, ...
    "GitDirty", statusCode == 0 && strlength(strip(string(statusText))) > 0, ...
    "GitStatusAvailable", statusCode == 0, ...
    "Event", string(eventName), ...
    "GeneratedAtUTC", string(datetime("now", TimeZone = "UTC")));
end
