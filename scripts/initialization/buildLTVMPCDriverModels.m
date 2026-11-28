function buildLTVMPCDriverModels()
%BUILDLTVMPCDRIVERMODELS Create independent driver and 7DOF/10DOF top models.
% Requires the Simulink Agentic Toolkit only when rebuilding model files.
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(genpath(fullfile(root,'scripts')));addpath(fullfile(root,'data'));
addpath(genpath(fullfile(root,'models')));addpath(fullfile(root,'suspension_geometry'));
toolkit=string(getenv('SATK_ROOT'));
if strlength(toolkit)==0
    homeDir=string(getenv('USERPROFILE'));
    if strlength(homeDir)==0, homeDir=string(getenv('HOME')); end
    toolkit=fullfile(homeDir,'.matlab','agentic-toolkits','simulink');
end
assert(isfolder(toolkit),'FSAE:SATK:ToolkitNotFound', ...
    'Simulink Agentic Toolkit was not found at "%s". Set SATK_ROOT or install it before rebuilding.',toolkit);
addpath(char(toolkit));
gate=library.settingsLookup();
assert(gate.gatePass,'FSAE:LTVMPC:LibrarySetup','Complete custom library setup before building.');
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary));section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension"]
    parameters.(group)=getValue(getEntry(section,group));
end
cfg=createLapSimulationConfig();
environment=struct('Gravity',9.80665,'RoadGripScale',ones(4,1), ...
    'RoadMuLimit',Inf(4,1),'AirDensity',1.225,'WindVelocityGlobal',zeros(3,1));
config=createLTVMPCDriverConfig(cfg.Driver,parameters,environment,cfg.Track.SampleDistance);
driver="LTVMPCPathTrackingDriver";
copyTemplate('AdaptiveAutocrossDriver',fullfile(root,'models','driver',driver+'.slx'));
workspace=get_param(driver,'ModelWorkspace');
assignin(workspace,'LTVDriverConfig',config);
assignin(workspace,'LTVControlSampleTime',config.ControlSampleTime);
edit(driver,{ ...
    struct('op','configure','target','blk_11','params',struct('System','LTVMPCDriver')), ...
    struct('op','configure','target','blk_11','params',struct('Config','LTVDriverConfig','Name','LTVMPCCore')), ...
    struct('op','configure','target','blk_6','params',struct('SampleTime','LTVControlSampleTime')), ...
    struct('op','configure','target','blk_7','params',struct('SampleTime','LTVControlSampleTime'))});
evalin(workspace,'clear AADDriverConfig AADControlSampleTime');save_system(driver);
for dynamics=["7DOF","10DOF"]
    top="FSAE_LTVMPC_"+dynamics;
    copyTemplate("FSAE_AdaptiveAutocross_"+dynamics,fullfile(root,'models','top',top+'.slx'));
    edit(top,{struct('op','configure','target','blk_8', ...
        'params',struct('ModelName',char(driver),'Name','LTVMPCDriver'))});
    save_system(top);
end
end

function copyTemplate(source,destination)
assert(~isfile(destination),'FSAE:LTVMPC:ModelExists', ...
    'Refusing to overwrite an existing LTV MPC model: %s',destination);
disp(model_read(char(source),'root','0'));
open_system(source);save_system(source,destination);open_system(destination);
end

function edit(model,operations)
report=model_edit(char(model),'root',jsonencode(operations),'incremental');disp(report);
disp(model_read(char(model),'root','0'));
check=model_check(char(model),'root','["unconnected_ports","unconnected_lines"]');disp(check);
assert(~contains(string(report),'status: partial') && ~contains(string(report),'status: error'), ...
    'FSAE:LTVMPC:ModelEdit','Model edit was not complete. Inspect tool diagnostics.');
assert(~contains(string(check),'severity: error'),'FSAE:LTVMPC:Connectivity','Connectivity error.');
end
