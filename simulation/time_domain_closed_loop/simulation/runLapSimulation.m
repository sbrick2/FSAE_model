%% FSAE 圈速时域仿真主程序
%RUNLAPSIMULATION 使用可选 7DOF/10DOF Plant 执行闭环圈速仿真。
%   本脚本不依赖 Base Workspace 残留变量，会自动初始化 FSAE_Simulation
%   MATLAB Project，生成所选场景、配置 SimulationInput，并在求解完成后显示赛道图窗，
%   整理七组基线或八组 adaptive 顶层 Bus 输出并保存到
%   results/time_domain_closed_loop/<event>。
%
%   输出文件包含：
%       TimeDomain-<track>-<save_time>.mat  变量名固定为 result；track 为赛道名
%       run_config.json             运行配置和场景元数据
%       simulation_summary.json     结果摘要和缺失信号
%       TimeDomain-<track>-<save_time>.fig  可选的 MATLAB FIG 最终赛道视图
%
%   运行示例：
%       run(fullfile(projectRoot, "simulation", "time_domain_closed_loop", ...
%           "simulation", "runLapSimulation.m"));
%   单位：位置/距离 m，时间 s，速度 m/s，加速度 m/s^2，角度 rad。
%   四轮顺序固定为 [FL, FR, RL, RR]。
%
%   配置结构分组与主要字段：
%     Track       - Name、SampleDistance、NumberOfLaps、ImagePath、UseSavedData、DataFolder
%     Vehicle     - TireModel（mf62/mf62_relaxation/ttc_map）、DynamicsModel（7DOF/10DOF）
%     SpeedPlanner- MotorSpeedUtilization、SpeedStep、ConstraintScale、
%                   LateralPointCount、EnvelopePointCount、PassCount、
%                   AllocationMode（fast/lp）、各加速度和搜索迭代上限、UseCache
%     Driver      - Model、路径/边界增益、曲率扫描范围、车辆性能约束
%     Simulation  - StopTime、FinishCheckPeriod、SolverProfile、
%                   SignalLogging、OutputDecimation
%     Visualization- Enabled
%     Output      - RunName、ResultsRoot、SaveRawSimulationOutput、
%                   SaveFinalTrackView、Overwrite
%   正常使用只需修改下方“圈速仿真参数选择区”；result 的可绘图字段包括
%   Track、Vehicle、Wheel、Tire、Powertrain、Battery、Driver、Actuator、
%   Controller 和 Sensor，空缺信号会列入 result.Meta.MissingSignals。

%% 圈速仿真参数选择区

projectRoot = string(fileparts(fileparts(fileparts(fileparts( ...
    mfilename("fullpath"))))));
addpath(fullfile(projectRoot, "scripts", "initialization"), "-begin");
addpath(fullfile(projectRoot, "scripts", "simulation"), "-begin");
addpath(fullfile(projectRoot, "suspension_geometry"), "-begin");
addpath(fullfile(projectRoot, "scripts", "replay"), "-begin");
addpath(fullfile(projectRoot, "scripts", "track"), "-begin");
addpath(fullfile(projectRoot, "scripts", "tire"), "-begin");
addpath(fullfile(projectRoot, "scripts", "ggv"), "-begin");
addpath(fullfile(projectRoot, "scripts", "lap_time"), "-begin");
addpath(fullfile(projectRoot, "scripts", "path_tracking"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Acceleration"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Skidpad"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Autocross"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "Endurance"), "-begin");
addpath(fullfile(projectRoot, "scenarios", "FSG2026"), "-begin");

% 图形界面可以在调用 RUN 前提供完整配置；普通脚本运行以规范默认配置为基础。
useInjectedConfig = exist("FSAE_GUI_RUN_CONFIG", "var") == 1 && ...
    isstruct(FSAE_GUI_RUN_CONFIG) && isscalar(FSAE_GUI_RUN_CONFIG);
if useInjectedConfig
    cfg = FSAE_GUI_RUN_CONFIG;
    clear FSAE_GUI_RUN_CONFIG
else
    % 完整字段定义见 scripts/simulation/createLapSimulationConfig.m
    cfg = createLapSimulationConfig();
    cfg.Track.Name = "autocross";            % "acceleration" | "braking" | "skidpad" | "autocross" | "endurance" | "fsg2026"
    cfg.Track.SampleDistance = 0.5;          % m
    cfg.Track.NumberOfLaps = 1;              % 仅 endurance 使用
    cfg.Vehicle.TireModel = "mf62";          % "mf62" | "mf62_relaxation" | "ttc_map"
    cfg.Vehicle.DynamicsModel = "7DOF";      % "7DOF" | "10DOF"
    cfg.Driver.Model = "adaptive_autocross"; % "adaptive_autocross" | "ltv_mpc" | "reference_speed"
    cfg.Simulation.StopTime = 90.0;          % s，NaN 使用场景默认运行时长
    cfg.Simulation.SolverProfile = "standard"; % "standard" | "fast"
    cfg.Visualization.Enabled = false;
    cfg.Output.RunName = "test";
end

progressFcn = [];
if useInjectedConfig && exist("FSAE_GUI_PROGRESS_FCN", "var") == 1 && ...
        isa(FSAE_GUI_PROGRESS_FCN, "function_handle")
    progressFcn = FSAE_GUI_PROGRESS_FCN;
end
clear FSAE_GUI_PROGRESS_FCN

%% 项目初始化和流程编排

notifyLapSimulationProgress(progressFcn, 1, "初始化项目和运行配置");
if ~isfield(cfg.Driver,"LTVMPC") || ...
        (isstruct(cfg.Driver.LTVMPC) && isempty(fieldnames(cfg.Driver.LTVMPC)))
    cfg.Driver.LTVMPC = createLTVMPCDriverOptions();
end
cfg = validateRunConfig(cfg);
previousFileGenConfig = Simulink.fileGenControl("getconfig");
fileGenCleanup = onCleanup(@() Simulink.fileGenControl("setconfig", ...
    "config", previousFileGenConfig));
project = initProject();
projectRoot = string(project.RootFolder);
if cfg.Driver.Model == "adaptive_autocross"
    adaptiveCache = fullfile(projectRoot, "cache", ...
        "adaptive_autocross_session_" + matlabProcessID);
    if ~isfolder(adaptiveCache)
        mkdir(adaptiveCache);
    end
    Simulink.fileGenControl("set", ...
        "CacheFolder", adaptiveCache, ...
        "CodeGenFolder", adaptiveCache, ...
        "createDir", true);
elseif cfg.Driver.Model == "ltv_mpc"
    ltvCache = fullfile(projectRoot,"cache","ltv_mpc_" + matlabProcessID);
    Simulink.fileGenControl("set","CacheFolder",ltvCache, ...
        "CodeGenFolder",ltvCache,"createDir",true);
end

notifyLapSimulationProgress(progressFcn, 2, "读取车辆参数和赛道");
parameters = readLapVehicleParameters(projectRoot, cfg.Vehicle.DynamicsModel);
parameters = applySuspensionKinematicsConfig(parameters,cfg);
parameters = resolveTireRuntimeParameters(parameters, cfg);
scenario = createLapScenario(cfg);
if isfield(scenario.Track, "TrackData") && ...
        scenario.Track.TrackData.Enabled
    if scenario.Track.TrackData.Loaded
        dataAction = "已加载";
    else
        dataAction = "已生成并保存";
    end
    fprintf("%s赛道数据：%s\n", ...
        dataAction, scenario.Track.TrackData.File);
end
notifyLapSimulationProgress(progressFcn, 3, "准备驾驶路径");
if cfg.Driver.Model == "braking_test"
    speedPlan = struct;
    notifyLapSimulationProgress(progressFcn, 4, "准备 100 km/h 全力制动测试");
elseif cfg.Driver.Model == "adaptive_autocross"
    racingLineDriver = cfg.Driver;
    racingLineDriver.CGToFrontAxle = ...
        parameterNumericValue(parameters, "Vehicle", "CGToFrontAxle");
    racingLineDriver.CGToRearAxle = ...
        parameterNumericValue(parameters, "Vehicle", "Wheelbase") - ...
        racingLineDriver.CGToFrontAxle;
    racingLineDriver.FrontHalfEnvelope = ...
        0.5 * parameterNumericValue(parameters, "Vehicle", "TrackFront") + ...
        0.5 * cfg.Driver.TireSectionWidth;
    racingLineDriver.RearHalfEnvelope = ...
        0.5 * parameterNumericValue(parameters, "Vehicle", "TrackRear") + ...
        0.5 * cfg.Driver.TireSectionWidth;
    [scenario.Track, racingLineReport] = planAdaptiveRacingLine( ...
        scenario.Track, racingLineDriver);
    scenario.RacingLineMetadata = racingLineReport;
    fprintf("优化赛车线：长度 %.3f -> %.3f m（缩短 %.3f m；" + ...
        "最大偏移 %.3f m；QP 约束违反 %.3g）\n", ...
        racingLineReport.CenterlineLength, ...
        racingLineReport.RacingLineLength, ...
        racingLineReport.LengthReduction, ...
        racingLineReport.MaximumAbsOffset, ...
        racingLineReport.ConstraintViolation);
    notifyLapSimulationProgress(progressFcn, 4, "计算目标速度与 GGV 约束");
    [scenario, speedPlan] = applyAdaptiveGGVSpeedCeiling( ...
        scenario, parameters, cfg);
    fprintf("自主驾驶员 GGV 上限：%.3g..%.3g m/s（预测 %.3g s；" + ...
        "原始 GGV %.3g s）\n", ...
        speedPlan.Metadata.MinimumReferenceSpeed, ...
        speedPlan.Metadata.MaximumReferenceSpeed, ...
        speedPlan.Metadata.PredictedLapTime, ...
        speedPlan.Metadata.BenchmarkGGVLapTime);
    notifyLapSimulationProgress(progressFcn, 4, "联合优化路径、速度与执行器控制");
    [scenario, parameters] = prepareMechanicalDriverScenario(scenario, parameters, cfg);
    fprintf("非线性最短时间规划：预测 %.3f s，求解 %.3f s，退出 %d，约束残差 %.3g\n", ...
        scenario.MechanicalMinimumTimePlan.Time,scenario.MechanicalMinimumTimePlan.SolveSeconds, ...
        scenario.MechanicalMinimumTimePlan.ExitFlag,scenario.MechanicalMinimumTimePlan.ConstraintViolation);
    effectiveStopTime = scenario.StopTime;
    if isfinite(cfg.Simulation.StopTime)
        effectiveStopTime = cfg.Simulation.StopTime;
    end
    fprintf("仿真运行窗口：%.3g s\n", effectiveStopTime);
    if isinf(cfg.Driver.MaximumGGVLapTimeRatio)
        fprintf("圈时验收限制已解除；GGV 时间比仅用于性能对比。\n");
    end
else
    notifyLapSimulationProgress(progressFcn, 4, "计算 GGV 参考速度");
    [scenario, speedPlan] = applyGGVReferenceSpeed( ...
        scenario, parameters, cfg);
    fprintf("GGV 参考速度：%.3g..%.3g m/s（%s，预测圈时 %.3g s）\n", ...
        speedPlan.Metadata.MinimumReferenceSpeed, ...
        speedPlan.Metadata.MaximumReferenceSpeed, ...
        speedPlan.Metadata.GGVSource, speedPlan.Metadata.PredictedLapTime);
end
notifyLapSimulationProgress(progressFcn, 5, "构建仿真输入");
[in, ~, parameters, scenario] = createLapSimulationInput(scenario, parameters, cfg);
replaySnapshot = createRaceReplaySnapshot(scenario, parameters, cfg);
runProvenance = createSimulationProvenance(scenario, parameters, cfg);
if cfg.Driver.Model == "adaptive_autocross"
    replaySnapshot.Driver.Architecture = "mechanical_nmpc_v2";
    replaySnapshot.Driver.Prediction = configureMechanicalActuatorPrediction( ...
        parameters, scenario.Environment,cfg.Driver);
    replaySnapshot.Driver.MinimumTimePlan = scenario.MechanicalMinimumTimePlan;
end

try
    notifyLapSimulationProgress(progressFcn, 6, "模型求解中");
    simulationTimer = tic;
    [simulationOutput, runInfo] = runSimulationWithProgress( ...
        in, scenario, cfg, progressFcn);
    simulationElapsedSeconds = toc(simulationTimer);
    notifyLapSimulationProgress(progressFcn, 7, "整理并校验仿真结果");
    result = collectLapSimulationResults(simulationOutput, scenario, cfg);
    timing=simulationOutput.SimulationMetadata.TimingInfo;
    result.Meta.SolverExecutionSeconds=timing.ExecutionElapsedWallTime;
    result.Meta.SimulationInitializationSeconds=timing.InitializationElapsedWallTime;
    result.Meta.SimulationWallSeconds=simulationElapsedSeconds;
    result.Meta.ExecutedSimulationSeconds=runInfo.ExecutedSimulationSeconds;
    result.Meta.ExecutedSimulationTimeSource=runInfo.ExecutionTimeSource;
    result.Meta.LastLoggedSimulationTime=double(simulationOutput.tout(end));
    result = attachSuspensionKinematicsResults(result,scenario,parameters,cfg);
    result.Meta.Replay = replaySnapshot;
    result.Meta.Provenance = runProvenance;
    result = deriveTirePredictionDiagnostics(result);
    result = deriveVehicleEnvelopeBoundaryMetrics( ...
        result, scenario, parameters, ...
        TireSectionWidth = cfg.Driver.TireSectionWidth);
    if cfg.Driver.Model == "adaptive_autocross"
        result = deriveAdaptivePerformanceMetrics(result, cfg.Driver);
    end
    result.Meta.UserAborted = runInfo.UserAborted;
    result.Meta.Completed = runInfo.Completed;
    result.Meta.StoppedAtFinish = runInfo.StoppedAtFinish;
    result.Meta.TrackIsClosed = logical(scenario.Track.IsClosed);
    result.Meta.SpeedControlMode = cfg.Driver.Model;
    result.Meta.ReferenceSpeedUsed = cfg.Driver.Model ~= "braking_test";
    if cfg.Driver.Model == "braking_test"
        result.Meta.DriverArchitecture = "speed_triggered_full_braking";
        result.Meta.MinimumTimePlanUsed = false;
        result.Meta.RacingLineUsed = false;
        result.Meta.GGVSpeedCeilingUsed = false;
        result.Meta.BrakingTest = scenario.Braking;
    end
    if cfg.Driver.Model == "ltv_mpc"
        result.Meta.DriverArchitecture = "low_order_ltv_mpc_v1";
        result.Meta.MinimumTimePlanUsed = false;
        result.Meta.RacingLineUsed = false;
        result.Meta.GGVSpeedCeilingUsed = true;
        ltvConfig = createLTVMPCDriverConfig(cfg.Driver, parameters, ...
            scenario.Environment, double(scenario.Track.SampleDistance));
        result.Meta.LTVMPC = ltvConfig.Options;
    end
    if cfg.Driver.Model == "adaptive_autocross"
        result.Meta.GGVSpeedCeilingUsed = false;
        result.Meta.RacingLineUsed = true;
        result.Meta.RacingLineSeed = racingLineReport;
        result.Meta.RacingLine = scenario.MechanicalMinimumTimePlan;
        result.Meta.MinimumTimePlanUsed = true;
        result.Meta.DriverArchitecture = "mechanical_nmpc_v2";
        result.Metrics.GGVLapTime = ...
            speedPlan.Metadata.BenchmarkGGVLapTime;
        result.Metrics.GGVLapTimeRatio = result.Metrics.LapTime / ...
            result.Metrics.GGVLapTime;
        result.Metrics.MaximumAllowedGGVLapTimeRatio = ...
            cfg.Driver.MaximumGGVLapTimeRatio;
        result.Metrics.MaximumAllowedLapTime = ...
            cfg.Driver.MaximumGGVLapTimeRatio * ...
            result.Metrics.GGVLapTime;
        qualification = validateAdaptiveAutocrossResult( ...
            result, ThrowOnFailure = false);
        result.Meta.AdaptiveQualificationPassed = qualification.Passed;
        result.Meta.AdaptiveQualificationFailedChecks = ...
            qualification.FailedChecks;
        result.Metrics.MaximumOutputStep = ...
            qualification.MaximumOutputStep;
    elseif cfg.Driver.Model == "braking_test"
        failedChecks = strings(0,1);
        if ~result.Meta.Valid, failedChecks(end+1) = "ResultValid"; end
        if ~runInfo.Completed, failedChecks(end+1) = "StandstillConfirmed"; end
        if ~result.Metrics.EventTiming.IsValid, failedChecks(end+1) = "BrakingTiming"; end
        qualification = struct("Passed", isempty(failedChecks), ...
            "MaximumOutputStep", max(diff(result.Time)), "FailedChecks", failedChecks);
        result.Meta.BrakingQualificationPassed = qualification.Passed;
        result.Meta.BrakingQualificationFailedChecks = failedChecks;
    else
        qualification = validateReferenceSpeedResult( ...
            result, ThrowOnFailure = false);
        result.Meta.ReferenceQualificationPassed = qualification.Passed;
        result.Meta.ReferenceQualificationFailedChecks = ...
            qualification.FailedChecks;
        result.Metrics.MaximumOutputStep = ...
            qualification.MaximumOutputStep;
    end
    result.Meta.Valid = result.Meta.Valid && qualification.Passed;
    notifyLapSimulationProgress(progressFcn, 8, "保存仿真结果");
    output = saveLapSimulationResults(result, scenario, cfg, ...
        SimulationOutput = simulationOutput);
    if cfg.Visualization.Enabled && strlength(output.FinalTrackViewFile) == 0
        displayFinalTrackView(scenario, result, cfg);
    end

    fprintf("FSAE 圈速仿真完成。\n");
    fprintf("仿真计算时间：%.3f s\n", simulationElapsedSeconds);
    fprintf("车辆动力学：%s（%s / %s）\n", ...
        cfg.Vehicle.DynamicsModel, cfg.Vehicle.TopModel, cfg.Vehicle.PlantModel);
    fprintf("结果目录：%s\n", output.Folder);
    fprintf("赛事时间：%.6g s\n", result.Metrics.EventTime);
    fprintf("圈时：%.6g s\n", result.Metrics.LapTime);
    fprintf("圈数：%d/%d\n", maxFinite(result.Track.LapIndex), scenario.NumberOfLaps);
    fprintf("最大合加速度：%.6g m/s^2\n", result.Metrics.MaximumAcceleration);
    fprintf("结果有效性：%s\n", string(result.Meta.Valid));
    fprintf("车辆包络最小净空：%.6g m\n", ...
        result.Metrics.MinimumVehicleEnvelopeClearance);
    fprintf("车辆包络最大越界：%.6g m（%d 点，%s）\n", ...
        result.Metrics.MaximumVehicleEnvelopeViolation, ...
        result.Metrics.VehicleEnvelopeViolationCount, ...
        passFail(result.Meta.VehicleEnvelopeWithinBoundary));
    if cfg.Driver.Model == "adaptive_autocross"
        if scenario.Track.IsClosed && ...
                isfinite(result.Metrics.MaximumAllowedGGVLapTimeRatio)
            fprintf("GGV 圈时比：%.6g / %.6g = %.3f（上限 %.3f）\n", ...
                result.Metrics.LapTime, result.Metrics.GGVLapTime, ...
                result.Metrics.GGVLapTimeRatio, ...
                result.Metrics.MaximumAllowedGGVLapTimeRatio);
        else
            fprintf("GGV 时间比：%.6g / %.6g = %.3f（性能对比项）\n", ...
                result.Metrics.LapTime, result.Metrics.GGVLapTime, ...
                result.Metrics.GGVLapTimeRatio);
        end
        fprintf("自适应驾驶员全圈资格：%s", ...
            passFail(result.Meta.AdaptiveQualificationPassed));
        if ~result.Meta.AdaptiveQualificationPassed
            fprintf("（%s）", strjoin( ...
                result.Meta.AdaptiveQualificationFailedChecks, ", "));
        end
        fprintf("\n");
    elseif cfg.Driver.Model == "braking_test"
        fprintf("制动时间：%.6g s，制动距离：%.6g m\n", ...
            result.Metrics.BrakingTime, result.Metrics.BrakingDistance);
        fprintf("制动测试资格：%s\n", passFail(result.Meta.BrakingQualificationPassed));
    else
        fprintf("参考速度驾驶员全圈资格：%s", ...
            passFail(result.Meta.ReferenceQualificationPassed));
        if ~result.Meta.ReferenceQualificationPassed
            fprintf("（%s）", strjoin( ...
                result.Meta.ReferenceQualificationFailedChecks, ", "));
        end
        fprintf("\n");
    end
    if ~isempty(result.Meta.MissingSignals)
        fprintf("缺失信号：%s\n", strjoin(result.Meta.MissingSignals, ", "));
    end
    clear fileGenCleanup
catch exception
    fprintf(2, "FSAE 圈速仿真失败：%s\n", exception.message);
    clear fileGenCleanup
    rethrow(exception);
end

%% 本地流程辅助函数

function notifyLapSimulationProgress(progressFcn, step, message)
if ~isempty(progressFcn)
    progressFcn(step, message);
end
end

function [simulationOutput, runInfo] = runSimulationWithProgress( ...
        in, scenario, cfg, progressFcn)
% 使用 R2024a+ Simulation 对象在仿真暂停点检查终点并刷新命令行进度。

runInfo = struct("UserAborted", false, "Completed", false, ...
    "StoppedAtFinish", false, "ExecutedSimulationSeconds", NaN, ...
    "ExecutionTimeSource", "simulation_object_time");

simulationObject = simulation(in);
cleanup = onCleanup(@() cleanupSimulationObject(simulationObject));
completionState = struct;
effectiveStopTime = scenario.StopTime;
if isfinite(cfg.Simulation.StopTime)
    effectiveStopTime = cfg.Simulation.StopTime;
end
finishCheckPeriod = cfg.Simulation.FinishCheckPeriod;
firstFinishCheck = finishCheckPeriod;
closedAdaptive = cfg.Driver.Model == "adaptive_autocross" && scenario.Track.IsClosed;
% 闭合最小时间驾驶员通常无需逐秒暂停。先在规划时长之后检查真实
% 门线，再按较长间隔检查；规划时长只决定检查点，完赛仍按实际轨迹判定。
if closedAdaptive && ...
        isfield(scenario,"MechanicalMinimumTimePlan") && ...
        scenario.MechanicalMinimumTimePlan.Accepted && ...
        isfinite(scenario.MechanicalMinimumTimePlan.Time) && ...
        scenario.MechanicalMinimumTimePlan.Time > 0
    estimatedTime = double(scenario.MechanicalMinimumTimePlan.Time);
    firstFinishCheck = max(finishCheckPeriod, 1.15 * estimatedTime + 2);
    finishCheckPeriod = max(finishCheckPeriod, min(10, 0.1 * estimatedTime));
end
nextPauseTime = min(firstFinishCheck, effectiveStopTime);
stopTimeTolerance = max(1e-9, ...
    10 * eps(max(abs(effectiveStopTime), 1)));
progressBar = createSimulationProgress(scenario);
progressCleanup = onCleanup(@() closeSimulationProgress( ...
    progressBar.Enabled));

while true
    finalStep = step(simulationObject, ...
        PauseTime = nextPauseTime);
    runInfo.ExecutedSimulationSeconds = double(simulationObject.Time);
    status = string(simulationObject.Status);
    partialOutput = simulationObject.SimulationOutput;
    partialResult = collectLapSimulationSnapshot(partialOutput);
    [completionState, eventComplete] = updateLapCompletionState( ...
        completionState, scenario, partialResult);
    if cfg.Driver.Model == "braking_test" && eventComplete
        % Check the complete trace once before stopping, so a speed spike
        % between pause points cannot masquerade as sustained standstill.
        checkedResult = collectLapSimulationResults(partialOutput, scenario, cfg);
        eventComplete = isLapSimulationComplete(checkedResult, scenario);
        completionState.Completed = eventComplete;
        if ~eventComplete
            completionState.StandstillSince = NaN;
        end
    end
    if closedAdaptive
        % 较长的首段可能已跨过起终点；从本次已执行的完整轨迹判定，
        % 避免仅比较两次暂停时的位置而漏计整圈。
        checkedResult = collectLapSimulationResults(partialOutput, scenario, cfg);
        eventComplete = isLapSimulationComplete(checkedResult, scenario);
        if isfield(checkedResult, "Track") && isfield(checkedResult.Track, "EventDistance") && ...
                ~isempty(checkedResult.Track.EventDistance)
            completionState.EventDistance = checkedResult.Track.EventDistance(end);
            completionState.UnwrappedDistance = completionState.EventDistance;
            if isfield(completionState, "TargetDistance") && ...
                    isfinite(completionState.TargetDistance) && completionState.TargetDistance > 0
                completionState.Progress = min(1, completionState.EventDistance / completionState.TargetDistance);
            end
        end
        completionState.Completed = eventComplete;
    end
    stopTimeReached = nextPauseTime >= ...
        effectiveStopTime - stopTimeTolerance;
    forceProgressUpdate = eventComplete || finalStep || ...
        status == "inactive" || stopTimeReached;
    progressBar = updateSimulationProgress(progressBar, ...
        completionState, partialResult, eventComplete, forceProgressUpdate, ...
        progressFcn);
    if eventComplete
        if status == "inactive"
            simulationOutput = partialOutput;
        else
            simulationOutput = stop(simulationObject);
        end
        runInfo.Completed = true;
        runInfo.StoppedAtFinish = true;
        return
    end
    if finalStep || status == "inactive" || stopTimeReached
        break
    end
    nextPauseTime = min(nextPauseTime + ...
        finishCheckPeriod, effectiveStopTime);
end

if string(simulationObject.Status) == "inactive"
    simulationOutput = simulationObject.SimulationOutput;
else
    simulationOutput = stop(simulationObject);
end
runInfo.Completed = completionState.Completed && ~runInfo.UserAborted;
end

function progressBar = createSimulationProgress(scenario)
% 创建命令行仿真进度条并输出初始状态。

targetLaps = 1;
if scenario.Track.IsClosed
    targetLaps = double(scenario.NumberOfLaps);
end
progressBar = struct( ...
    "Enabled", true, ...
    "BrakingTest", lower(string(scenario.Event)) == "braking", ...
    "Width", 30, ...
    "UpdatePeriod", 0.25, ...
    "Timer", [], ...
    "LastTextLength", 0, ...
    "TargetDistance", double(scenario.Track.Length) * targetLaps);
if progressBar.Enabled
    progressBar = renderSimulationProgress(progressBar, 0, 0);
end
end

function progressBar = updateSimulationProgress(progressBar, ...
        completionState, snapshot, eventComplete, forceUpdate, progressFcn)
% 按赛程距离显示完成比例，并限制命令行刷新频率以免拖慢仿真。

if ~progressBar.Enabled || (~forceUpdate && ...
        toc(progressBar.Timer) < progressBar.UpdatePeriod)
    return
end

eventDistance = 0;
fraction = 0;
if isfield(completionState, "EventDistance") && ...
        isfinite(completionState.EventDistance)
    eventDistance = max(0, double(completionState.EventDistance));
end
if isfield(completionState, "Progress") && ...
        isfinite(completionState.Progress)
    fraction = min(max(double(completionState.Progress), 0), 1);
end
if eventComplete
    if ~progressBar.BrakingTest
        eventDistance = progressBar.TargetDistance;
    end
    fraction = 1;
end

simulationTime = 0;
if ~isempty(snapshot.Time) && isfinite(snapshot.Time(end))
    simulationTime = double(snapshot.Time(end));
end
progressBar = renderSimulationProgress(progressBar, ...
    fraction, simulationTime, eventDistance);
notifyLapSimulationProgress(progressFcn, 6, ...
    sprintf("模型求解中：%.0f%%，t=%.1f s", ...
    100 * fraction, simulationTime));
end

function progressBar = renderSimulationProgress(progressBar, ...
        fraction, simulationTime, eventDistance)
% 使用退格符原地重绘纯 ASCII 进度条，兼容 MATLAB 命令行窗口。

arguments
    progressBar (1, 1) struct
    fraction (1, 1) double
    simulationTime (1, 1) double
    eventDistance (1, 1) double = 0
end

filledWidth = min(progressBar.Width, ...
    floor(fraction * progressBar.Width));
barText = [repmat('#', 1, filledWidth), ...
    repmat('-', 1, progressBar.Width - filledWidth)];
if progressBar.BrakingTest
    progressText = sprintf( ...
        "Simulation [%s] %6.2f%% | distance=%8.1f m | t=%8.2f s", ...
        barText, 100*fraction, eventDistance, simulationTime);
else
progressText = sprintf( ...
    "Simulation [%s] %6.2f%% | %8.1f/%8.1f m | t=%8.2f s", ...
    barText, 100 * fraction, eventDistance, ...
    progressBar.TargetDistance, simulationTime);
end
if progressBar.LastTextLength > 0
    fprintf(1, "%s", repmat(sprintf('\b'), 1, ...
        progressBar.LastTextLength));
end
fprintf(1, "%s", progressText);
progressBar.LastTextLength = strlength(progressText);
progressBar.Timer = tic;
end

function closeSimulationProgress(enabled)
% 保证正常返回或异常退出后，后续命令行信息从新行开始。

if enabled
    fprintf(1, "\n");
end
end

function displayFinalTrackView(scenario, result, cfg)
% 最终图显示失败不应阻止已完成的仿真结果保存。

try
    createFinalTrackViewFigure(scenario, result, cfg, Visible = "on");
catch exception
    warning("FSAE:Lap:FinalViewDisplayFailed", ...
        "最终赛道图显示失败，仿真结果仍将保存：%s", exception.message);
end
end

function cleanupSimulationObject(simulationObject)
try
    status = string(simulationObject.Status);
    if any(status == ["running", "paused", "initialized", "initializing"])
        terminate(simulationObject);
    end
catch
    % 清理阶段不覆盖原始仿真异常。
end
end

function parameters = readLapVehicleParameters(projectRoot, dynamicsModel)
dictionaryPath = fullfile(projectRoot, "data", "VehicleData.sldd");
assert(isfile(dictionaryPath), "FSAE:Lap:MissingDictionary", ...
    "车辆数据字典不存在：%s。", dictionaryPath);
dictionary = Simulink.data.dictionary.open(dictionaryPath);
cleanup = onCleanup(@() close(dictionary));
designData = getSection(dictionary, "Design Data");
groups = ["Vehicle", "Tire", "Aero", "Powertrain", "Battery", "Brake"];
groups = [groups, "TireSelectedProfile", "TireMFParameters", "TireInputPressurePa", ...
    "TireMapPoints", "TireMapForces", "TireMapScale", "TireMapLowerBound", "TireMapUpperBound"];
parameters = struct;
for groupName = groups
    entry = getEntry(designData, char(groupName));
    parameters.(char(groupName)) = getValue(entry);
end
selection = resolveVehicleDynamicsModel(dynamicsModel);
if selection.Name == "10DOF"
    for groupName = ["Vehicle10DOFSuspension", "Vehicle10DOFInitialState"]
        try
            entry = getEntry(designData, char(groupName));
        catch exception
            error("FSAE:Lap:Missing10DOFParameter", ...
                "10DOF 仿真缺少数据字典条目 %s：%s", ...
                groupName, exception.message);
        end
        parameters.(char(groupName)) = getValue(entry);
    end
end
end

function cfg = validateRunConfig(cfg)
if ~isfield(cfg, "Track") || ~isfield(cfg, "Vehicle") || ...
        ~isfield(cfg, "SpeedPlanner") || ~isfield(cfg, "Driver") || ...
        ~isfield(cfg, "Simulation") || ~isfield(cfg, "Visualization") || ...
        ~isfield(cfg, "Output")
    error("FSAE:Lap:MissingConfigGroup", ...
        "cfg 必须包含 Track、Vehicle、SpeedPlanner、Driver、Simulation、Visualization、Output 七组。");
end
if ~isfield(cfg.Vehicle, "DynamicsModel")
    error("FSAE:Lap:MissingDynamicsModel", ...
        "Vehicle.DynamicsModel 必须为 7DOF 或 10DOF。");
end
dynamicsSelection = resolveVehicleDynamicsModel( ...
    string(cfg.Vehicle.DynamicsModel));
cfg.Vehicle.DynamicsModel = dynamicsSelection.Name;
cfg.Vehicle.TopModel = dynamicsSelection.TopModel;
cfg.Vehicle.PlantModel = dynamicsSelection.PlantModel;
cfg.Vehicle.CoreModel = dynamicsSelection.CoreModel;
if ~isfield(cfg.Driver, "Model")
    cfg.Driver.Model = "reference_speed";
end
cfg.Driver.Model = lower(string(cfg.Driver.Model));
cfg.Driver = resolveDriverControlSwitches(cfg.Driver);
if lower(string(cfg.Track.Name)) == "braking"
    cfg.Driver.Model = "braking_test";
    assert(any(lower(string(cfg.Vehicle.TireModel)) == ["mf62", "mf62_relaxation"]), ...
        "FSAE:Braking:TireModel", "制动测试使用 mf62 或 mf62_relaxation 轮胎模型。");
elseif cfg.Driver.Model == "braking_test"
    error("FSAE:Braking:TrackRequired", "braking_test 驾驶员仅用于 braking 场景。");
end
if ~isscalar(cfg.Driver.Model) || ...
        ~any(cfg.Driver.Model == ["reference_speed", "adaptive_autocross", "ltv_mpc", "braking_test"])
    error("FSAE:Lap:InvalidDriverModel", ...
        "Driver.Model 必须为 reference_speed、adaptive_autocross 或 ltv_mpc。");
end
if cfg.Driver.Model == "braking_test"
    cfg.Vehicle.TopModel = "FSAE_Braking_" + cfg.Vehicle.DynamicsModel;
elseif cfg.Driver.Model == "adaptive_autocross"
    cfg.Vehicle.TopModel = ...
        "FSAE_AdaptiveAutocross_" + cfg.Vehicle.DynamicsModel;
else
    cfg.SpeedPlanner = validateSpeedPlannerConfig( ...
        cfg.SpeedPlanner, cfg.Vehicle.TireModel);
    if cfg.Driver.Model == "ltv_mpc"
        cfg.Vehicle.TopModel = "FSAE_LTVMPC_" + cfg.Vehicle.DynamicsModel;
    end
end
for fieldName = ["HeadingGain", "CrossTrackGain", ...
        "MaximumSteeringRate", "MaximumDeceleration"]
    if ~isfield(cfg.Driver, fieldName)
        error("FSAE:Lap:MissingDriverConfig", ...
            "cfg.Driver 缺少字段 %s。", fieldName);
    end
    value = cfg.Driver.(char(fieldName));
    if ~isscalar(value) || ~isfinite(value) || value <= 0
        error("FSAE:Lap:InvalidDriverConfig", ...
            "Driver.%s 收到 %g，必须为正有限数。", fieldName, value);
    end
end
if cfg.Driver.Model == "adaptive_autocross"
    cfg.Driver = validateAdaptiveDriverConfig(cfg.Driver);
    cfg.Driver.CurvatureFilterHalfWindow = resolveAdaptiveCurvatureHalfWindow( ...
        cfg.Driver.SpeedPreviewStep, cfg.Driver.CurvatureFilterHalfWindow, ...
        cfg.Track.SampleDistance);
end

if ~isfield(cfg.Simulation, "StopTime") || ~isscalar(cfg.Simulation.StopTime) || ...
        ~(isnan(cfg.Simulation.StopTime) || ...
        (isfinite(cfg.Simulation.StopTime) && cfg.Simulation.StopTime > 0))
    error("FSAE:Lap:InvalidStopTime", ...
        "Simulation.StopTime 收到 %g，必须为 NaN 或正数（单位：s）。", ...
        cfg.Simulation.StopTime);
end
if ~isfield(cfg.Simulation, "FinishCheckPeriod") || ...
        ~isscalar(cfg.Simulation.FinishCheckPeriod) || ...
        ~isfinite(cfg.Simulation.FinishCheckPeriod) || ...
        cfg.Simulation.FinishCheckPeriod <= 0
    error("FSAE:Lap:InvalidFinishCheckPeriod", ...
        "Simulation.FinishCheckPeriod 收到 %g，必须为正有限数（单位：s）。", ...
        cfg.Simulation.FinishCheckPeriod);
end
if ~isfield(cfg.Simulation, "SolverProfile")
    error("FSAE:Lap:MissingSolverProfile", ...
        "Simulation.SolverProfile 必须为 fast 或 standard。");
end
cfg.Simulation.SolverProfile = lower(string(cfg.Simulation.SolverProfile));
if ~isscalar(cfg.Simulation.SolverProfile) || ...
        ~any(cfg.Simulation.SolverProfile == ["fast", "standard"])
    error("FSAE:Lap:InvalidSolverProfile", ...
        "Simulation.SolverProfile 收到 '%s'，允许值为 fast 或 standard。", ...
        cfg.Simulation.SolverProfile);
end
if ~isfield(cfg.Simulation, "SignalLogging") || ...
        ~islogical(cfg.Simulation.SignalLogging) || ...
        ~isscalar(cfg.Simulation.SignalLogging)
    error("FSAE:Lap:InvalidSignalLogging", ...
        "Simulation.SignalLogging 必须为 logical 标量。");
end
if ~isfield(cfg.Simulation, "OutputDecimation") || ...
        ~isscalar(cfg.Simulation.OutputDecimation) || ...
        ~isfinite(cfg.Simulation.OutputDecimation) || ...
        cfg.Simulation.OutputDecimation < 1 || ...
        cfg.Simulation.OutputDecimation ~= round(cfg.Simulation.OutputDecimation)
    error("FSAE:Lap:InvalidOutputDecimation", ...
        "Simulation.OutputDecimation 收到 %g，必须为正整数。", ...
        cfg.Simulation.OutputDecimation);
end
if cfg.Driver.Model == "braking_test"
    cfg.Simulation.FinishCheckPeriod = min(cfg.Simulation.FinishCheckPeriod,0.1);
    cfg.Simulation.OutputDecimation = 1;
end
if ~isfield(cfg.Output, "RunName") || strlength(string(cfg.Output.RunName)) == 0
    error("FSAE:Lap:InvalidRunName", "Output.RunName 不能为空。");
end
if ~islogical(cfg.Visualization.Enabled) || ~isscalar(cfg.Visualization.Enabled)
    error("FSAE:Lap:InvalidLogicalOption", ...
        "Visualization.Enabled 必须为 logical 标量。");
end
end

function driver = validateAdaptiveDriverConfig(driver)
previewDefaults = struct( ...
    "PreviewBrakingEnabled", false, ...
    "PreviewBrakingActivationDistance", 45.0, ...
    "PreviewBrakeFeedforwardGain", 0.65, ...
    "PreviewBrakingDecelerationScale", 0.90, ...
    "EnableTC", false);
previewNames = string(fieldnames(previewDefaults));
for fieldName = previewNames.'
    if ~isfield(driver, char(fieldName))
        driver.(char(fieldName)) = previewDefaults.(char(fieldName));
    end
end
positiveFields = ["BoundaryGain", "MaximumSteeringAngle", ...
    "MinimumSteeringSpeed", "ProjectionSearchDistance", ...
    "MinimumSteeringPreview", "SteeringPreviewTime", ...
    "MaximumSteeringPreview", "LateralAccelerationLimit", ...
    "MaximumAcceleration", "PlanningDeceleration", "MaximumSpeed", ...
    "SpeedPreviewDistance", ...
    "SpeedPreviewStep", "CurvatureSafetyFactor", "SpeedSafetyFactor", ...
    "SpeedKp", "SpeedKi", "SpeedFeedforwardGain", ...
    "ExitSpeedFeedforwardGain", "PreviewBrakingActivationDistance", ...
    "PreviewBrakeFeedforwardGain", "PreviewBrakingDecelerationScale", ...
    "AntiWindupGain", "BoundaryReserve", ...
    "EmergencyBoundaryMargin", "TireSectionWidth", ...
    "GGVConstraintScale", ...
    "RacingLineBoundaryReserve", "RacingLineMaximumOffset", ...
    "RacingLineOffsetVariationWeight", ...
    "RacingLineMaximumOffsetRate", ...
    "RacingLineLockCurvatureThreshold", ...
    "RacingLineLockBufferDistance", ...
    "RacingLineCurvaturePenaltyWeight", ...
    "RacingLineStartLockDistance", ...
    "ReferencePathCurvatureBlendStart", ...
    "ReferencePathCurvatureBlendEnd", ...
    "BoundaryPreviewDistance"];
missing = positiveFields(~isfield(driver, cellstr(positiveFields)));
if ~isempty(missing)
    error("FSAE:AAD:MissingDriverConfig", ...
        "adaptive_autocross 驾驶员缺少字段：%s。", strjoin(missing, ", "));
end
for fieldName = positiveFields
    value = driver.(char(fieldName));
    if ~isscalar(value) || ~isfinite(value) || value <= 0
        error("FSAE:AAD:InvalidDriverConfig", ...
            "Driver.%s 必须为正有限标量。", fieldName);
    end
end
if ~isfield(driver, "MaximumGGVLapTimeRatio") || ...
        ~isnumeric(driver.MaximumGGVLapTimeRatio) || ...
        ~isscalar(driver.MaximumGGVLapTimeRatio) || ...
        ~isreal(driver.MaximumGGVLapTimeRatio) || ...
        isnan(driver.MaximumGGVLapTimeRatio) || ...
        driver.MaximumGGVLapTimeRatio <= 0
    error("FSAE:AAD:InvalidDriverConfig", ...
        "Driver.MaximumGGVLapTimeRatio 必须为正标量；Inf 表示解除圈时限制。");
end
if driver.MinimumSteeringPreview > driver.MaximumSteeringPreview
    error("FSAE:AAD:InvalidSteeringPreview", ...
        "MinimumSteeringPreview 不得大于 MaximumSteeringPreview。");
end
if driver.SpeedSafetyFactor > 1
    error("FSAE:AAD:InvalidSpeedSafetyFactor", ...
        "SpeedSafetyFactor 必须位于 (0, 1]。 ");
end
if driver.CurvatureSafetyFactor < 1
    error("FSAE:AAD:InvalidCurvatureSafetyFactor", ...
        "CurvatureSafetyFactor 必须大于或等于 1。");
end

if driver.GGVConstraintScale > 1
    error("FSAE:AAD:InvalidGGVConstraintScale", ...
        "GGVConstraintScale 必须位于 (0, 1]。");
end
if driver.SpeedFeedforwardGain > 1 || ...
        driver.ExitSpeedFeedforwardGain > 1 || ...
        driver.ExitSpeedFeedforwardGain < driver.SpeedFeedforwardGain
    error("FSAE:AAD:InvalidSpeedFeedforwardGain", ...
        "速度前馈增益必须位于 (0, 1]，且出弯增益不得低于基础增益。");
end
if driver.PreviewBrakeFeedforwardGain > 1 || ...
        driver.PreviewBrakingDecelerationScale > 1
    error("FSAE:AAD:InvalidPreviewBrakingGain", ...
        "预见制动前馈增益和减速度比例必须位于 (0, 1]。");
end
if ~islogical(driver.PreviewBrakingEnabled) || ...
        ~isscalar(driver.PreviewBrakingEnabled)
    error("FSAE:AAD:InvalidPreviewBrakingEnable", ...
        "Driver.PreviewBrakingEnabled 必须为 logical 标量。");
end
if driver.ReferencePathCurvatureBlendStart >= ...
        driver.ReferencePathCurvatureBlendEnd
    error("FSAE:AAD:InvalidReferencePathCurvatureBlend", ...
        "ReferencePathCurvatureBlendStart 必须小于 BlendEnd。");
end
if ~isfield(driver, "ReferencePathMaximumBlend") || ...
        ~isscalar(driver.ReferencePathMaximumBlend) || ...
        ~isfinite(driver.ReferencePathMaximumBlend) || ...
        driver.ReferencePathMaximumBlend < 0 || ...
        driver.ReferencePathMaximumBlend > 1
    error("FSAE:AAD:InvalidReferencePathMaximumBlend", ...
        "ReferencePathMaximumBlend 必须位于 [0, 1]。");
end
if driver.PlanningDeceleration > driver.MaximumDeceleration
    error("FSAE:AAD:InvalidPlanningDeceleration", ...
        "PlanningDeceleration 不得大于 MaximumDeceleration。");
end
if driver.SpeedPreviewDistance / driver.SpeedPreviewStep > 255
    error("FSAE:AAD:PreviewCapacityExceeded", ...
        "SpeedPreviewDistance/SpeedPreviewStep 不得大于 255。");
end
if ~isfield(driver, "CurvatureFilterHalfWindow") || ...
        driver.CurvatureFilterHalfWindow < 0 || ...
        driver.CurvatureFilterHalfWindow ~= ...
        round(driver.CurvatureFilterHalfWindow) || ...
        driver.CurvatureFilterHalfWindow > 20
    error("FSAE:AAD:InvalidCurvatureWindow", ...
        "CurvatureFilterHalfWindow 必须为 0..20 的整数。");
end
if ~isfield(driver, "EnableTV") || ...
        ~islogical(driver.EnableTV) || ~isscalar(driver.EnableTV)
    error("FSAE:AAD:InvalidEnableTV", ...
        "Driver.EnableTV 必须为 logical 标量。");
end
if ~islogical(driver.EnableTC) || ~isscalar(driver.EnableTC)
    error("FSAE:AAD:InvalidEnableTC", ...
        "Driver.EnableTC 必须为 logical 标量。");
end
end

function value = parameterNumericValue(parameters, groupName, fieldName)
assert(isfield(parameters, groupName) && ...
    isfield(parameters.(groupName), fieldName), ...
    "FSAE:Lap:MissingParameter", ...
    "Missing parameter %s.%s.", groupName, fieldName);
value = parameters.(groupName).(fieldName);
if isstruct(value) && isfield(value, "Value")
    value = value.Value;
end
assert(isnumeric(value) && isscalar(value) && isfinite(value), ...
    "FSAE:Lap:InvalidParameter", ...
    "Parameter %s.%s must be finite and scalar.", groupName, fieldName);
value = double(value);
end

function [scenario, plan] = applyAdaptiveGGVSpeedCeiling( ...
        scenario, parameters, cfg)
plannerCfg = cfg;
plannerCfg.SpeedPlanner.ConstraintScale = cfg.Driver.GGVConstraintScale;
plannerCfg.SpeedPlanner.ReferenceMaximumSpeed = cfg.Driver.MaximumSpeed;
plannerCfg.SpeedPlanner.ReferenceMaximumAcceleration = ...
    cfg.Driver.MaximumAcceleration;
plannerCfg.SpeedPlanner.ReferencePlanningDeceleration = ...
    cfg.Driver.PlanningDeceleration;
plannerCfg.SpeedPlanner.ReferenceLateralAccelerationLimit = ...
    cfg.Driver.LateralAccelerationLimit;
plannerCfg.SpeedPlanner.ReferenceSpeedSafetyFactor = 1.0;
[scenario, plan] = applyGGVReferenceSpeed( ...
    scenario, parameters, plannerCfg);
scenario.ReferenceSpeedSource = ...
    "GGV speed-planning line with centerline path and boundary control";
scenario.Track.ReferenceSpeedSource = scenario.ReferenceSpeedSource;
end

function planner = validateSpeedPlannerConfig(planner, tireModel)
required = ["MotorSpeedUtilization", "SpeedStep", "ConstraintScale", ...
    "LateralPointCount", "EnvelopePointCount", "PassCount", ...
    "AllocationMode", "MaxLateralAcceleration", ...
    "MaxLongitudinalAcceleration", "MaxBisectionIterations", ...
    "LongitudinalBracketPointCount", "MaxSearchExpansionCount", ...
    "UseCache", "ReferenceMaximumSpeed", ...
    "ReferenceMaximumAcceleration", "ReferencePlanningDeceleration", ...
    "ReferenceLateralAccelerationLimit", "ReferenceSpeedSafetyFactor"];
missing = required(~isfield(planner, cellstr(required)));
if ~isempty(missing)
    error("FSAE:Lap:MissingSpeedPlannerConfig", ...
        "cfg.SpeedPlanner 缺少字段：%s。", strjoin(missing, ", "));
end
if ~any(lower(string(tireModel)) == ["mf62", "mf62_relaxation", "ttc_map"])
    error("FSAE:Lap:GGVTireModel", ...
        "GGV 速度规划要求 Vehicle.TireModel 为 mf62、mf62_relaxation 或 ttc_map。");
end
for fieldName = ["SpeedStep", "MaxLateralAcceleration", ...
        "MaxLongitudinalAcceleration", "ReferenceMaximumSpeed", ...
        "ReferenceMaximumAcceleration", "ReferencePlanningDeceleration", ...
        "ReferenceLateralAccelerationLimit"]
    value = planner.(char(fieldName));
    if ~isscalar(value) || ~isfinite(value) || value <= 0
        error("FSAE:Lap:InvalidSpeedPlannerValue", ...
            "SpeedPlanner.%s 必须为正有限标量。", fieldName);
    end
end
for fieldName = ["MotorSpeedUtilization", "ConstraintScale", ...
        "ReferenceSpeedSafetyFactor"]
    value = planner.(char(fieldName));
    if ~isscalar(value) || ~isfinite(value) || value <= 0 || value > 1
        error("FSAE:Lap:InvalidSpeedPlannerScale", ...
            "SpeedPlanner.%s 必须在 (0, 1] 内。", fieldName);
    end
end
for fieldName = ["LateralPointCount", "EnvelopePointCount", ...
        "PassCount", "MaxBisectionIterations", ...
        "LongitudinalBracketPointCount"]
    value = planner.(char(fieldName));
    if ~isscalar(value) || ~isfinite(value) || value < 1 || ...
            value ~= round(value)
        error("FSAE:Lap:InvalidSpeedPlannerInteger", ...
            "SpeedPlanner.%s 必须为正整数。", fieldName);
    end
end
if planner.LateralPointCount < 3 || planner.EnvelopePointCount < 12 || ...
        planner.LongitudinalBracketPointCount < 9 || ...
        mod(planner.LongitudinalBracketPointCount, 2) == 0
    error("FSAE:Lap:InvalidSpeedPlannerResolution", ...
        "GGV 分辨率要求 LateralPointCount>=3、EnvelopePointCount>=12，" + ...
        "且 LongitudinalBracketPointCount>=9 并为奇数。");
end
if ~isscalar(planner.MaxSearchExpansionCount) || ...
        ~isfinite(planner.MaxSearchExpansionCount) || ...
        planner.MaxSearchExpansionCount < 0 || ...
        planner.MaxSearchExpansionCount ~= round(planner.MaxSearchExpansionCount)
    error("FSAE:Lap:InvalidSpeedPlannerExpansion", ...
        "SpeedPlanner.MaxSearchExpansionCount 必须为非负整数。");
end
planner.AllocationMode = lower(string(planner.AllocationMode));
if ~isscalar(planner.AllocationMode) || ...
        ~any(planner.AllocationMode == ["fast", "lp"])
    error("FSAE:Lap:InvalidSpeedPlannerAllocation", ...
        "SpeedPlanner.AllocationMode 必须为 fast 或 lp。");
end
if ~islogical(planner.UseCache) || ~isscalar(planner.UseCache)
    error("FSAE:Lap:InvalidSpeedPlannerCache", ...
        "SpeedPlanner.UseCache 必须为 logical 标量。");
end
end

function value = maxFinite(data)
if isempty(data)
    value = NaN;
else
    finiteData = double(data(isfinite(data)));
    if isempty(finiteData)
        value = NaN;
    else
        value = max(finiteData);
    end
end
end

function label = passFail(condition)
if condition
    label = "PASS";
else
    label = "FAIL";
end
end
