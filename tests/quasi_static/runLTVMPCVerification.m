function summary=runLTVMPCVerification(options)
%RUNLTVMPCVERIFICATION Run controller contracts and native closed-loop checks.
arguments
    options.FullLap (1,1) logical = false
    options.DynamicsModel (1,1) string = "10DOF"
    options.RunUnitTests (1,1) logical = true
end
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(genpath(fullfile(root,'scripts')));addpath(genpath(fullfile(root,'models')));
addpath(fullfile(root,'data'));addpath(fullfile(root,'tests','quasi_static'));
addpath(fullfile(root,'suspension_geometry'));addpath(genpath(fullfile(root,'scenarios')));
Simulink.fileGenControl('set','CacheFolder',fullfile(root,'cache','ltv_mpc'), ...
    'CodeGenFolder',fullfile(root,'cache','ltv_mpc'),'createDir',true);
folder=fullfile(root,'results','ltv_mpc');if ~isfolder(folder),mkdir(folder);end
tests=matlab.unittest.TestResult.empty;
if options.RunUnitTests
    tests=runtests(fullfile(root,'tests','quasi_static','LTVMPCDriverTest.m'));
    disp(tests);assert(all([tests.Passed]),'FSAE:LTVMPC:TestsFailed','Controller tests failed.');
end
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary));section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension","Vehicle10DOFInitialState"]
    parameters.(group)=getValue(getEntry(section,group));
end
cfg=createLapSimulationConfig();cfg.Driver.Model="ltv_mpc";
cfg.Vehicle.DynamicsModel=options.DynamicsModel;
cfg.Track.DataFolder=fullfile(folder,'trackdata');cfg.Track.SampleDistance=0.5;
cfg.Track.UseSavedData=false;
cfg.Simulation.StopTime=5;
if options.FullLap,cfg.Simulation.StopTime=160;end
scenario=createLapScenario(cfg);
parameters=applySuspensionKinematicsConfig(parameters,cfg);
[scenario,speedPlan]=applyGGVReferenceSpeed(scenario,parameters,cfg);
if options.FullLap
    cfg.Simulation.StopTime=max(90,1.3*speedPlan.Metadata.PredictedLapTime+5);
end
in=createLapSimulationInput(scenario,parameters,cfg);
wall=tic;out=sim(in);wallSeconds=toc(wall);
result=collectLapSimulationResults(out,scenario,cfg);
result=deriveVehicleEnvelopeBoundaryMetrics(result,scenario,parameters, ...
    TireSectionWidth=cfg.Driver.TireSectionWidth);
timing=out.SimulationMetadata.TimingInfo;
summary=struct('TestCount',numel(tests),'TestsPassed',all([tests.Passed]), ...
    'DynamicsModel',options.DynamicsModel,'SimulationSeconds',out.tout(end), ...
    'WallSeconds',wallSeconds,'ExecutionSeconds',timing.ExecutionElapsedWallTime, ...
    'InitializationSeconds',timing.InitializationElapsedWallTime,'Valid',result.Meta.Valid, ...
    'LapTime',result.Metrics.LapTime,'Completed',isLapSimulationComplete(result,scenario), ...
    'MinimumEnvelopeClearance',result.Metrics.MinimumVehicleEnvelopeClearance, ...
    'MaximumEnvelopeViolation',result.Metrics.MaximumVehicleEnvelopeViolation, ...
    'MaximumSpeed',max(result.Vehicle.Speed),'MaximumOutputStep',max(diff(result.Time)), ...
    'MPCFallbackFraction',mean(result.DriverDebug.FallbackActive), ...
    'MPCFeasibleFraction',mean(result.DriverDebug.PredictionFeasible));
disp(jsonencode(summary));save(fullfile(folder,'verification_'+options.DynamicsModel+'.mat'), ...
    'summary','result','cfg','scenario','speedPlan','tests','-v7.3');
assert(summary.Valid && summary.MaximumSpeed>1 && summary.MaximumEnvelopeViolation<=1e-9, ...
    'FSAE:LTVMPC:ClosedLoop','Native closed-loop check failed.');
if options.FullLap
    assert(summary.Completed,'FSAE:LTVMPC:FullLap','Driver did not complete the lap.');
end
end
