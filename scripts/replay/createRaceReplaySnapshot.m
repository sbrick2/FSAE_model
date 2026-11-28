function snapshot = createRaceReplaySnapshot(scenario, parameters, cfg, options)
%CREATERACEREPLAYSNAPSHOT Capture effective geometry and parameters before a run.
%   Save this struct in result.Meta.Replay. TireMetadata can be supplied to
%   avoid any dictionary dependency (for imported or externally run results).
arguments
    scenario (1, 1) struct
    parameters (1, 1) struct
    cfg (1, 1) struct
    options.TireMetadata (1, 1) struct = struct
    options.DictionaryPath (1, 1) string = ""
end
root = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
dictionaryPath = options.DictionaryPath;
if dictionaryPath == ""
    dictionaryPath = fullfile(root, "data", "VehicleData.sldd");
end
geometry = struct;
for field = ["Wheelbase", "CGToFrontAxle", "TrackFront", "TrackRear"]
    geometry.(field) = raceReplayValue(parameters, "Vehicle." + field, NaN);
end
geometry.TireWidth = raceReplayValue(cfg, "Driver.TireSectionWidth", 0.2);
geometry.WheelLength = 2 * raceReplayValue(parameters, "Tire.UnloadedRadius", ...
    raceReplayValue(parameters, "Tire.EffectiveRadius", 0.2));
geometry.Approximate = false;
geometry.SteeringTable = suspensionAckermannParameters(parameters.Vehicle);
geometry.SuspensionKinematicsTable = suspensionKinematicsParameters(parameters.Vehicle);
geometry.Source = "当次运行参数；车身外形为示意";
driver = raceReplayValue(cfg, "Driver", struct);
driver.SteeringWheelRatio = NaN;
if any(lower(string(raceReplayValue(driver, "Model", ""))) == ["adaptive_autocross","ltv_mpc"])
    driver.SteeringWheelRatio = 1;
    if geometry.SteeringTable(1,5)>0.5 && isfield(driver,"MaximumSteeringAngle")
        driver.MaximumSteeringAngle=min(driver.MaximumSteeringAngle, ...
            min(-geometry.SteeringTable(1,1),geometry.SteeringTable(end,1)));
    end
end
tire = options.TireMetadata;
if isempty(fieldnames(tire))
    tire.Model = lower(string(raceReplayValue(cfg, "Vehicle.TireModel", "")));
    tire.RoadGripScale = raceReplayValue(scenario, "Environment.RoadGripScale", NaN);
    tire.RoadMuLimit = raceReplayValue(scenario, "Environment.RoadMuLimit", NaN);
    tire.ForceEpsilon = raceReplayValue(parameters, "Tire.ForceEpsilon", NaN);
    tire.ParameterSource = dictionaryPath;
    runtimeNames = strings(1, 0);
    metadataNames = strings(1, 0);
    if any(tire.Model == ["mf62", "mf62_relaxation"])
        runtimeNames = "TireMFParameters";
        metadataNames = "Parameters";
        tire.CapacityReference = "steady_state_mf62";
    elseif tire.Model == "ttc_map"
        runtimeNames = ["TireMapPoints", "TireMapForces", "TireMapScale", ...
            "TireMapLowerBound", "TireMapUpperBound"];
        metadataNames = ["MapPoints", "MapForces", "MapScale", ...
            "MapLowerBound", "MapUpperBound"];
    end
    if tire.Model == "mf62_relaxation"
        runtimeNames(end + 1) = "TireRelaxation";
        metadataNames(end + 1) = "Relaxation";
        tire.ForceResponse = "first_order_effective_slip";
    end
    supplied = isfield(parameters, cellstr(runtimeNames));
    for index = find(supplied)
        tire.(metadataNames(index)) = parameters.(runtimeNames(index));
    end
    if any(~supplied) && isfile(dictionaryPath)
        dictionary = Simulink.data.dictionary.open(dictionaryPath);
        cleanup = onCleanup(@() close(dictionary));
        section = getSection(dictionary, "Design Data");
        for index = find(~supplied)
            tire.(metadataNames(index)) = getValue(getEntry(section, runtimeNames(index)));
        end
        clear cleanup
    end
end
snapshot = struct("Version", "1.0", "CapturedAt", ...
    string(datetime("now", "Format", "yyyy-MM-dd'T'HH:mm:ss")), ...
    "Source", "运行开始前的有效参数", "WheelOrder", ["FL", "FR", "RL", "RR"], ...
    "Track", raceReplayValue(scenario, "Track", struct), ...
    "Geometry", geometry, "Driver", driver, "Tire", tire);
snapshot.Units = struct("Position", "m", "Angle", "rad", ...
    "Force", "N", "Torque", "N*m", "AngularSpeed", "rad/s", ...
    "Power", "W", "PedalRequest", "0..1");
end
