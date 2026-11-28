function configureAdaptiveAutocrossDriverChart()
%CONFIGUREADAPTIVEAUTOCROSSDRIVERCHART Refresh predictive-driver default data.
%   Retained public entry point. The core lives in MechanicalActuatorPredictiveDriver
%   (MATLAB System), and its source is compiled directly without chart copying.
projectRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
load_system(fullfile(projectRoot,'models','driver','AdaptiveAutocrossDriver.slx'));
blocks=find_system('AdaptiveAutocrossDriver','SearchDepth',1,'BlockType','MATLABSystem');
assert(isscalar(blocks),'FSAE:AAD:MissingPredictiveCore', ...
    'The driver model must contain the MechanicalActuatorPredictiveDriver System block.');
dictionary=Simulink.data.dictionary.open(fullfile(projectRoot,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary));
section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension"]
    parameters.(group)=getValue(getEntry(section,group));
end
cfg=createLapSimulationConfig();
environment=struct('Gravity',9.80665,'RoadGripScale',ones(4,1),'RoadMuLimit',Inf(4,1), ...
    'AirDensity',1.225,'WindVelocityGlobal',zeros(3,1));
% Interface defaults deliberately contain no accepted driving plan. The
% public simulation-input factory supplies the mission optimization result.
plan=struct('Accepted',false,'Station',[0,1],'State',zeros(22,2),'Control',zeros(6,1));
config=createMechanicalActuatorDriverConfig(cfg.Driver,parameters,environment,cfg.Track.SampleDistance, ...
    plan,RequireAccepted=false);
workspace=get_param('AdaptiveAutocrossDriver','ModelWorkspace');
previous=whos(workspace);
for index=1:numel(previous)
    name=string(previous(index).name);
    if startsWith(name,"AAD") && ~any(name==["AADDriverConfig","AADControlSampleTime"])
        evalin(workspace,"clear "+name);
    end
end
assignin(workspace,'AADDriverConfig',config);
assignin(workspace,'AADControlSampleTime',config.ControlSampleTime);
save_system('AdaptiveAutocrossDriver');
load_system(fullfile(projectRoot,'models','controller','MechanicalControlVehicleController.slx'));
controller=get_param('MechanicalControlVehicleController','ModelWorkspace');
assignin(controller,'MechanicalControlConfig',struct( ...
    'Prediction',config.Prediction,'ControlSampleTime',0.005));
save_system('MechanicalControlVehicleController');
end
