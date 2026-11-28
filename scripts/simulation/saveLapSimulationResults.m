function output = saveLapSimulationResults(result, scenario, cfg, options)
%SAVELAPSIMULATIONRESULTS 保存规范化圈速结果及机器可读摘要。
%   OUTPUT = SAVELAPSIMULATIONRESULTS(RESULT, SCENARIO, CFG) 创建
%   results/time_domain_closed_loop/<event>/<timestamp>_<run_name>/，保存变量名固定为
%   result 的 TimeDomain-<track>-<save_time>.mat、run_config.json、
%   simulation_summary.json 和同名的可选 FIG/PNG。
%   <track> 取自 scenario.Track.Name，时间为上海时间 yyyyMMdd_HHmmss_SSS。
%   默认不覆盖已有运行目录；原始
%   Simulink.SimulationOutput 只有在 CFG.Output.SaveRawSimulationOutput=true
%   时另存。长度 m、时间 s、速度 m/s、角度 rad，四轮顺序为 [FL, FR, RL, RR]。
%
%   可选参数：
%       SimulationOutput  原始 Simulink.SimulationOutput
%       ReplaySnapshot    当次运行开始前捕获的回放快照；不读取当前参数补造历史快照

arguments
    result (1, 1) struct
    scenario (1, 1) struct
    cfg (1, 1) struct
    options.SimulationOutput = []
    options.ReplaySnapshot (1, 1) struct = struct
end

projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
addpath(fullfile(projectRoot, "scripts", "track"), "-begin");
if isfield(cfg.Output, "ResultsRoot") && strlength(string(cfg.Output.ResultsRoot)) > 0
    resultsRoot = string(cfg.Output.ResultsRoot);
else
    resultsRoot = fullfile(projectRoot, "results", ...
        "time_domain_closed_loop");
end
eventName = lower(string(scenario.Event));
runName = makeSafeRunName(cfg.Output.RunName);
savedAt = datetime("now", TimeZone = "Asia/Shanghai", Format = "yyyyMMdd_HHmmss");
timeStamp = string(savedAt);
resultStem = makeSimulationResultFileStem("TimeDomain", ...
    scenario.Track, eventName, savedAt);
baseName = timeStamp + "_" + runName;
runFolder = makeUniqueRunFolder(fullfile(resultsRoot, eventName), baseName, ...
    cfg.Output.Overwrite);
if ~isfolder(runFolder)
    mkdir(runFolder);
end

resultPath = fullfile(runFolder, resultStem + ".mat");
configPath = fullfile(runFolder, "run_config.json");
summaryPath = fullfile(runFolder, "simulation_summary.json");
rawPath = "";
figurePath = "";
figureImagePath = "";
provenancePath = "";

result.Meta.OutputFolder = string(runFolder);
result.Meta.ResultFile = string(resultPath);
savedAt.Format = "yyyy-MM-dd'T'HH:mm:ss.SSS";
result.Meta.SavedAt = string(savedAt);
if ~isempty(fieldnames(options.ReplaySnapshot))
    result.Meta.Replay = options.ReplaySnapshot;
end
save(char(resultPath), "result", "-v7.3");

if cfg.Output.SaveRawSimulationOutput && ~isempty(options.SimulationOutput)
    rawStem = makeSimulationResultFileStem("TimeDomainRaw", ...
        scenario.Track, eventName, savedAt);
    rawPath = fullfile(runFolder, rawStem + ".mat");
    simulationOutput = options.SimulationOutput;
    save(char(rawPath), "simulationOutput", "-v7.3");
end

configRecord = struct( ...
    "SchemaVersion", result.SchemaVersion, ...
    "Config", cfg, ...
    "Scenario", struct( ...
        "ID", getValue(scenario, "ID", ""), ...
        "Event", getValue(scenario, "Event", ""), ...
        "Description", getValue(scenario, "EventDescription", ""), ...
        "ReferenceSpeedSource", getValue(scenario, "ReferenceSpeedSource", ""), ...
        "SpeedPlanner", getValue(scenario, "SpeedPlannerMetadata", struct()), ...
        "NumberOfLaps", getValue(scenario, "NumberOfLaps", 1), ...
        "TrackLength", getValue(scenario.Track, "Length", NaN), ...
        "TrackSampleDistance", getValue(scenario.Track, "SampleDistance", NaN), ...
        "TrackSourceCsv", getValue(scenario.Track, "SourceCsv", ""), ...
        "TrackSourceImage", getValue(scenario.Track, "SourceImage", "")));
writeJson(configPath, configRecord);
if isfield(result.Meta, "Provenance") && ~isempty(fieldnames(result.Meta.Provenance))
    provenance = result.Meta.Provenance;
    snapshots = intersect(fieldnames(provenance), ...
        {'EffectiveParameters', 'EffectiveScenario', 'EffectiveConfig'});
    manifest = rmfield(provenance, snapshots);
    provenancePath = fullfile(runFolder, "provenance.json");
    writeJson(provenancePath, manifest);
end

summary = struct( ...
    "SchemaVersion", result.SchemaVersion, ...
    "Valid", result.Meta.Valid, ...
    "Completed", getValue(result.Meta, "Completed", false), ...
    "StoppedAtFinish", getValue(result.Meta, "StoppedAtFinish", false), ...
    "UserAborted", getValue(result.Meta, "UserAborted", false), ...
    "DriverModel", getValue(result.Meta, "SpeedControlMode", "unknown"), ...
    "ReferenceSpeedUsed", getValue(result.Meta, ...
        "ReferenceSpeedUsed", true), ...
    "AdaptiveQualificationPassed", getValue(result.Meta, ...
        "AdaptiveQualificationPassed", false), ...
    "AdaptiveQualificationFailedChecks", getValue(result.Meta, ...
        "AdaptiveQualificationFailedChecks", strings(0, 1)), ...
    "ReferenceQualificationPassed", getValue(result.Meta, ...
        "ReferenceQualificationPassed", false), ...
    "ReferenceQualificationFailedChecks", getValue(result.Meta, ...
        "ReferenceQualificationFailedChecks", strings(0, 1)), ...
    "VehicleEnvelope", struct( ...
        "DataValid", getValue(result.Meta, ...
            "VehicleEnvelopeDataValid", false), ...
        "WithinBoundary", getValue(result.Meta, ...
            "VehicleEnvelopeWithinBoundary", false), ...
        "Method", getValue(result.Meta, ...
            "VehicleEnvelopeMethod", "not evaluated"), ...
        "TireSectionWidth", getValue(result.Meta, ...
            "VehicleEnvelopeTireSectionWidth", NaN)), ...
    "ScenarioID", result.Meta.ScenarioID, ...
    "Event", result.Meta.Event, ...
    "SimulationTime", makeRange(result.Time), ...
    "Distance", makeRange(result.Distance), ...
    "Metrics", result.Metrics, ...
    "MissingSignals", result.Meta.MissingSignals, ...
    "NonFiniteSignals", result.Meta.NonFiniteSignals, ...
    "DimensionIssues", result.Meta.DimensionIssues, ...
    "SavedResult", string(resultPath));
if provenancePath ~= ""
    summary.ProvenanceFile = provenancePath;
    summary.SourceSHA256 = result.Meta.Provenance.Source.SHA256;
    summary.ParameterSHA256 = result.Meta.Provenance.ParameterSHA256;
end
writeJson(summaryPath, summary);

if cfg.Output.SaveFinalTrackView
    [figurePath, figureImagePath] = saveFinalTrackView( ...
        runFolder, scenario, result, cfg, resultStem);
end

output = struct( ...
    "Folder", string(runFolder), ...
    "ResultFile", string(resultPath), ...
    "ConfigFile", string(configPath), ...
    "SummaryFile", string(summaryPath), ...
    "ProvenanceFile", string(provenancePath), ...
    "RawSimulationOutputFile", string(rawPath), ...
    "FinalTrackViewFile", string(figurePath), ...
    "FinalTrackViewImage", string(figureImagePath));
end

function runFolder = makeUniqueRunFolder(eventFolder, baseName, overwrite)
if ~isfolder(eventFolder)
    mkdir(eventFolder);
end
runFolder = fullfile(eventFolder, baseName);
if overwrite || ~isfolder(runFolder)
    return
end
counter = 1;
while isfolder(runFolder)
    runFolder = fullfile(eventFolder, baseName + "_" + sprintf("%02d", counter));
    counter = counter + 1;
end
end

function name = makeSafeRunName(value)
% Preserve Unicode and punctuation; only replace characters forbidden in paths.
name = string(regexprep(char(string(value)), '[<>:"/\\|?*\x00-\x1F]', "_"));
% Windows removes trailing periods and spaces from directory names.
name = regexprep(name, "[. ]+$", "");
if strlength(name) == 0
    name = "run";
end
end

function value = getValue(data, fieldName, defaultValue)
if isfield(data, fieldName)
    value = data.(fieldName);
else
    value = defaultValue;
end
end

function range = makeRange(data)
if isempty(data)
    range = [NaN, NaN];
else
    data = double(data(:));
    finiteData = data(isfinite(data));
    if isempty(finiteData)
        range = [NaN, NaN];
    else
        range = [finiteData(1), finiteData(end)];
    end
end
end

function writeJson(path, value)
jsonText = jsonencode(value, PrettyPrint = true);
fileIdentifier = fopen(path, "w", "n", "UTF-8");
assert(fileIdentifier >= 0, "FSAE:Lap:JsonOpenFailed", ...
    "无法写入 JSON 文件：%s。", path);
cleanup = onCleanup(@() fclose(fileIdentifier));
fwrite(fileIdentifier, jsonText, "char");
end

function [figurePath, imagePath] = ...
        saveFinalTrackView(runFolder, scenario, result, cfg, resultStem)
figureHandle = [];
keepVisible = isfield(cfg, "Visualization") && ...
    isfield(cfg.Visualization, "Enabled") && ...
    logical(cfg.Visualization.Enabled);
visibleMode = "off";
if keepVisible
    visibleMode = "on";
end
try
    figureHandle = createFinalTrackViewFigure( ...
        scenario, result, cfg, Visible = visibleMode);
    if ~keepVisible
        figureCleanup = onCleanup(@() closeFigureIfValid(figureHandle));
    end
    figurePath = fullfile(runFolder, resultStem + ".fig");
    imagePath = fullfile(runFolder, resultStem + ".png");
    savefig(figureHandle, figurePath);
    exportgraphics(figureHandle, imagePath, "Resolution", 180);
catch exception
    closeFigureIfValid(figureHandle);
    warning("FSAE:Lap:FinalViewFailed", ...
        "最终赛道图保存失败，结果 MAT/JSON 仍已保存：%s", exception.message);
    figurePath = "";
    imagePath = "";
end
end

function closeFigureIfValid(figureHandle)
if ~isempty(figureHandle) && isgraphics(figureHandle, "figure")
    close(figureHandle);
end
end
