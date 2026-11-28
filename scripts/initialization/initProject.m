function project = initProject()
%INITPROJECT Open the FSAE project and report ProjectFoundation readiness.

projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
try
    project = currentProject;
    if ~strcmpi(string(project.RootFolder), projectRoot)
        close(project);
        project = openProject(projectRoot);
    end
catch
    project = openProject(projectRoot);
end

addpath(fullfile(projectRoot,"suspension_geometry"),"-begin");
addpath(fullfile(projectRoot,"scripts","simulation"),"-begin");

% Keep the project default under cache, but isolate generated MEX targets
% for each MATLAB process. Another session can have a shared target loaded,
% which prevents rebuilding its DLL on Windows and breaks model references.
generatedFolder = fullfile(project.RootFolder, "cache");
if ~isfolder(generatedFolder)
    mkdir(generatedFolder);
end
project.SimulinkCacheFolder = generatedFolder;
project.SimulinkCodeGenFolder = generatedFolder;
project.DependencyCacheFile = fullfile(generatedFolder, "dep_cache.graphml");
Simulink.fileGenControl( ...
    "set", ...
    "CacheFolder", char(fullfile(generatedFolder,"simulink","session_"+matlabProcessID)), ...
    "CodeGenFolder", char(fullfile(generatedFolder,"simulink","session_"+matlabProcessID)), ...
    "createDir", true);

dictionaryPath = fullfile(project.RootFolder, "data", "VehicleData.sldd");
assert(isfile(dictionaryPath), "FSAE:MissingDictionary", ...
    "VehicleData.sldd is missing. Run setupProject first.");

dictionary = Simulink.data.dictionary.open(dictionaryPath);
cleanup = onCleanup(@() close(dictionary));
designData = getSection(dictionary, "Design Data");
requiredBuses = ["TrackReferenceBus", "DriverCommandBus", ...
    "ActuatorCommandBus", "VehicleStateBus", "WheelStateBus", ...
    "PowertrainStateBus", "EnvironmentBus", "SensorBus", ...
    "ControllerDebugBus", "DriverDebugBus", "ScoringBus", ...
    "MechanicalDriverCommandBus", "MechanicalDriverDebugBus"];
for busName = requiredBuses
    getEntry(designData, busName);
end

fprintf("FSAE project initialized: %s\n", project.RootFolder);
fprintf("Resolved %d Bus definitions from VehicleData.sldd.\n", numel(requiredBuses));
fprintf("Unverified physical parameters remain placeholders until supporting data is imported.\n");
end
