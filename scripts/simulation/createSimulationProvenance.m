function provenance = createSimulationProvenance(scenario, parameters, cfg, options)
%CREATESIMULATIONPROVENANCE Capture effective inputs before model execution.
%   Effective snapshots live in the result MAT. The JSON manifest contains
%   their hashes plus source/input file hashes and Git working-tree state.
arguments
    scenario (1, 1) struct
    parameters (1, 1) struct
    cfg (1, 1) struct
    options.ProjectRoot (1, 1) string = string(fileparts(fileparts(fileparts(mfilename("fullpath")))))
    options.InputFiles (:, 1) string = ["data/VehicleData.sldd"; "data/TireData/TireModelData.mat"]
end
root = options.ProjectRoot;
source = fingerprintSimulationFiles(root, ["scripts/**/*.m"; ...
    "simulation/**/*.m"; "scenarios/**/*.m"; "models/**/*.slx"; ...
    "apps/**/*.m"; "suspension_geometry/*.m"; "FSAE_Simulation.prj"]);
inputs = options.InputFiles;
if isfield(cfg, "Vehicle") && isfield(cfg.Vehicle, "TireModel") && ...
        string(cfg.Vehicle.TireModel) == "mf62_relaxation"
    inputs(end + 1) = "data/TireData/relaxation/TireRelaxationData.mat";
end
if isfield(cfg, "Vehicle") && isfield(cfg.Vehicle, "SuspensionKinematicsFile") && ...
        strlength(strtrim(string(cfg.Vehicle.SuspensionKinematicsFile))) > 0
    inputs(end + 1) = strtrim(string(cfg.Vehicle.SuspensionKinematicsFile));
end
if isfield(scenario, "Track")
    if isfield(scenario.Track, "TrackData") && ...
            isfield(scenario.Track.TrackData, "File")
        trackFile = string(scenario.Track.TrackData.File);
        if strlength(trackFile) > 0
            inputs(end + 1) = erase(trackFile, root + filesep);
        end
    end
    if isfield(scenario.Track, "SourceImage") && ...
            strlength(strtrim(string(scenario.Track.SourceImage))) > 0 && ...
            isfile(strtrim(string(scenario.Track.SourceImage)))
        inputs(end + 1) = strtrim(string(scenario.Track.SourceImage));
    end
    isFsg2026 = (isfield(scenario, "TrackSelectionName") && ...
        lower(string(scenario.TrackSelectionName)) == "fsg2026") || ...
        (isfield(scenario.Track, "Name") && ...
        lower(string(scenario.Track.Name)) == "fsg2026");
    if isFsg2026
        inputs = [inputs; ...
            "data/TrackData/FSG26_centerline_1000m.csv"; ...
            "data/TrackData/FSG26_centerline_pixels.csv"];
        fsgImage = "data/TrackData/FSG26_map_v20260726_main.jpg";
        if isfile(fullfile(root, fsgImage))
            inputs(end + 1) = fsgImage;
        end
    end
end
inputFiles = fingerprintSimulationFiles(root, inputs);
[commitStatus, commitText] = system(sprintf('git -C "%s" rev-parse HEAD', root));
[statusCode, statusText] = system(sprintf( ...
    'git -C "%s" status --porcelain --untracked-files=all', root));
git = struct("Commit", "UNAVAILABLE", "Dirty", false, ...
    "StatusAvailable", statusCode == 0, "WorktreeStatus", "");
if commitStatus == 0
    git.Commit = strip(string(commitText));
end
if statusCode == 0
    git.WorktreeStatus = strip(string(statusText));
    git.Dirty = strlength(git.WorktreeStatus) > 0;
end
provenance = struct("Version", "1.0", ...
    "CapturedAt", string(datetime("now", TimeZone = "Asia/Shanghai", ...
        Format = "yyyy-MM-dd'T'HH:mm:ss.SSSXXX")), ...
    "MATLABVersion", string(version), "MATLABRelease", string(version("-release")), ...
    "Git", git, "Source", source, "InputFiles", inputFiles, ...
    "ParameterSHA256", hashValue(parameters), ...
    "ScenarioSHA256", hashValue(scenario), "ConfigSHA256", hashValue(cfg), ...
    "EffectiveParameters", parameters, "EffectiveScenario", scenario, ...
    "EffectiveConfig", cfg);
end

function value = hashValue(data)
digest = java.security.MessageDigest.getInstance("SHA-256");
digest.update(unicode2native(jsonencode(data, ConvertInfAndNaN = false), "UTF-8"));
bytes = typecast(int8(digest.digest()), "uint8");
value = lower(string(reshape(dec2hex(bytes, 2).', 1, [])));
end
