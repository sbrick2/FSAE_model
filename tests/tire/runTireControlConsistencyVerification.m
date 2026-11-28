function report = runTireControlConsistencyVerification(options)
%RUNTIRECONTROLCONSISTENCYVERIFICATION Compare production MF62/relaxation runs.
%   Uses identical configurations, copied track inputs and finite stop times.
%   LengthScales rows are [sigma_x scale, sigma_y scale]. A smoke run checks
%   signals only; only RunFullEvents=true qualifies complete events.
arguments
    options.Tracks (1, :) string = ["acceleration", "skidpad", "autocross"]
    options.Drivers (1, :) string = ["reference_speed", "ltv_mpc"]
    options.DynamicsModels (1, :) string = ["7DOF", "10DOF"]
    options.LengthScales (:, 2) double {mustBeFinite, mustBePositive} = [1, 1]
    options.RunFullEvents (1, 1) logical = true
    options.SmokeDurationSeconds (1, 1) double {mustBePositive, mustBeFinite} = 2
    options.MaximumPlanningSeconds (1, 1) double {mustBePositive} = 600
    options.OutputFolder (1, 1) string = ""
end
root = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
originalPath = path;
pathCleanup = onCleanup(@() path(originalPath));
addpath(genpath(fullfile(root, "scripts")), genpath(fullfile(root, "scenarios")), ...
    genpath(fullfile(root, "models")), fullfile(root, "suspension_geometry"));
folder = options.OutputFolder;
if folder == ""
    folder = fullfile(root, "results", "tire", "control_consistency", ...
        string(datetime("now", TimeZone = "Asia/Shanghai", Format = "yyyyMMdd_HHmmss_SSS")));
end
trackFolder = fullfile(folder, "trackdata");
if ~isfolder(trackFolder), mkdir(trackFolder); end
inputs = ["data/VehicleData.sldd"; "data/TireData/TireModelData.mat"; ...
    "data/TireData/relaxation/TireRelaxationData.mat"; ...
    "trackdata/" + options.Tracks(:) + ".mat"];
before = fingerprintSimulationFiles(root, inputs);
for track = options.Tracks
    source = fullfile(root, "trackdata", track + ".mat");
    if isfile(source)
        copyfile(source, fullfile(trackFolder, track + ".mat"));
    end
end
rows = struct("Key", {}, "Passed", {}, "Completed", {}, "BaselineFile", {}, ...
    "TransientFile", {}, "SigmaXScale", {}, "SigmaYScale", {}, "FailedChecks", {}, "Error", {});
for track = options.Tracks
    for driver = options.Drivers
        for dynamics = options.DynamicsModels
            key = track + "_" + driver + "_" + dynamics;
            cfg = createLapSimulationConfig();
            cfg.Track.Name = track;
            cfg.Track.DataFolder = trackFolder;
            cfg.Driver.Model = driver;
            cfg.Driver.MinimumTimeMaximumSolveSeconds = options.MaximumPlanningSeconds;
            cfg.Vehicle.DynamicsModel = dynamics;
            cfg.Vehicle.TireModel = "mf62";
            cfg.Output.SaveFinalTrackView = false;
            cfg.Output.ResultsRoot = fullfile(folder, "runs");
            cfg.Output.RunName = key + "_mf62";
            cfg.Simulation.StopTime = options.SmokeDurationSeconds;
            baseline = struct;
            baselineFile = "";
            baselineError = "";
            try
                if options.RunFullEvents
                    scenario = createLapScenario(cfg);
                    parameters = readParameters(root);
                    [~, plan] = applyGGVReferenceSpeed(scenario, parameters, cfg);
                    cfg.Simulation.StopTime = max(20, 2 * plan.Metadata.PredictedLapTime + 10);
                end
                [baseline, baselineFile] = executeCase(root, cfg);
            catch exception
                baselineError = string(getReport(exception, "extended", "hyperlinks", "off"));
            end
            for index = 1:size(options.LengthScales, 1)
                scales = options.LengthScales(index, :);
                pairKey = key + "_sigma_" + join(string(scales), "_");
                row = struct("Key", pairKey, "Passed", false, "Completed", false, ...
                    "BaselineFile", baselineFile, "TransientFile", "", ...
                    "SigmaXScale", scales(1), "SigmaYScale", scales(2), ...
                    "FailedChecks", "", "Error", baselineError);
                if baselineError == ""
                    cfg.Vehicle.TireModel = "mf62_relaxation";
                    cfg.Vehicle.RelaxationLengthScale = scales;
                    cfg.Output.RunName = pairKey;
                    try
                        [transient, row.TransientFile] = executeCase(root, cfg);
                        pair = compareTireControlResults(baseline, transient, ...
                            RequireCompletion = options.RunFullEvents);
                        row.Passed = pair.Passed;
                        row.Completed = baseline.Meta.Completed && transient.Meta.Completed;
                        row.FailedChecks = strjoin(pair.FailedChecks, ", ");
                        save(fullfile(folder, pairKey + ".mat"), "pair");
                        writetable(pair.Comparison, fullfile(folder, pairKey + ".csv"));
                    catch exception
                        row.Error = string(getReport(exception, "extended", "hyperlinks", "off"));
                    end
                end
                rows(end + 1) = row; %#ok<AGROW>
                summary = struct2table(rows);
                writetable(summary, fullfile(folder, "summary.csv"));
                assert(isequal(before, fingerprintSimulationFiles(root, inputs)), ...
                    "FSAE:TireConsistency:InputChanged", "Production dictionary or source inputs changed.");
                fprintf("TIRE PAIR %s passed=%d completed=%d %s\n", ...
                    pairKey, row.Passed, row.Completed, row.FailedChecks);
            end
        end
    end
end
report = struct("Passed", ~isempty(rows) && all([rows.Passed]), ...
    "FullEvents", options.RunFullEvents, "Options", options, ...
    "Summary", struct2table(rows), "InputFiles", before, "OutputFolder", folder);
save(fullfile(folder, "report.mat"), "report");
disp(report.Summary);
end

function [result, file] = executeCase(root, cfg)
result = struct;
FSAE_GUI_RUN_CONFIG = cfg; %#ok<NASGU>
FSAE_GUI_PROGRESS_FCN = @(step, message) fprintf("TIRE STEP %d %s\n", step, message); %#ok<NASGU>
run(fullfile(root, "simulation", "time_domain_closed_loop", "simulation", "runLapSimulation.m"));
file = output.ResultFile;
end

function parameters = readParameters(root)
dictionary = Simulink.data.dictionary.open(fullfile(root, "data", "VehicleData.sldd"));
cleanup = onCleanup(@() close(dictionary));
section = getSection(dictionary, "Design Data");
parameters = struct;
for group = ["Vehicle", "Tire", "Aero", "Powertrain", "Battery", "Brake", ...
        "Vehicle10DOFSuspension", "Vehicle10DOFInitialState", "TireSelectedProfile"]
    parameters.(group) = getValue(getEntry(section, group));
end
end
