function report = runSuspensionClosedLoopVerification()
%RUNSUSPENSIONCLOSEDLOOPVERIFICATION File override through the complete lap input.
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(fullfile(root,'scripts','initialization')); initProject();
addpath(fullfile(root,'scenarios','Skidpad'));
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary)); section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake", ...
        "Vehicle10DOFSuspension","Vehicle10DOFInitialState"]
    parameters.(group)=getValue(getEntry(section,group));
end
data=readSuspensionHardpoints(fullfile(root,'suspension_geometry','example_hardpoints.csv'));
data.Corners=data.Corners([1;3]);
data.Points=cellfun(@(t)t(1:9,:),data.Points([1;3]),UniformOutput=false);
data.AxisProvided=false(2,1);
suspensionProfile=createSuspensionKinematicsProfile(data,(-50:2:50)', ...
    MirrorMissingCorners=true,InitialCamber_deg=[-2;-1],InitialToe_deg=[0.5;0.2]);
destination=fullfile(root,'suspension_geometry','results','vehicle_integration');
if ~isfolder(destination), mkdir(destination); end
file=fullfile(destination,'closedloop_profile.mat'); save(file,'suspensionProfile');
cfg=createLapSimulationConfig(); cfg.Driver.Model="reference_speed";
cfg.Vehicle.DynamicsModel="10DOF"; cfg.Vehicle.SuspensionKinematicsFile=file;
cfg.Simulation.StopTime=0.2;
scenario=createPathTrackingSkidpadScenario(TargetSpeed=8,SampleDistance=0.5, ...
    UseSavedData=false,DataFolder=fullfile(root,'cache','suspension_geometry','closedloop_track'));
scenario.InitialState.Ux=8;
scenario.InitialState.WheelSpeed=repmat(8/parameters.Tire.EffectiveRadius.Value,4,1);
input=createLapSimulationInput(scenario,parameters,cfg);
effective=applySuspensionKinematicsConfig(parameters,cfg);
output=sim(input);
result=collectLapSimulationResults(output,scenario,cfg);
result=attachSuspensionKinematicsResults(result,scenario,effective,cfg);
assert(~isempty(result.Wheel.SuspensionDeflection),'Missing lap wheel-travel diagnostics.');
assert(result.Meta.SuspensionKinematics.ProfileFile==file,'Missing effective profile provenance.');
assert(max(abs(result.Wheel.CamberAngle(1,:)-deg2rad([-2 2 -1 1])))<1e-8, ...
    'The top-level lap model did not receive the curve file override.');
assert(all(isfinite(result.Wheel.CamberAngle),'all') && all(isfinite(result.Wheel.SteerAngle),'all'));
report=struct('Passed',true,'TopModel',input.ModelName,'StopTime_s',result.Time(end), ...
    'CamberInitial_rad',result.Wheel.CamberAngle(1,:), ...
    'ClampedSampleCount',result.Meta.SuspensionClampedSampleCount,'ProfileFile',file);
save(fullfile(destination,'closedloop_verification.mat'),'report','result');
disp(report);
end
