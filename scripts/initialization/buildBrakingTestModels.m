function buildBrakingTestModels()
%BUILDBRAKINGTESTMODELS Create the braking driver and paired 7DOF/10DOF tops.
%   Uses the Simulink Agentic Toolkit to edit independent copies of the
%   LTV-MPC interface templates. Existing model files are never overwritten.
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(genpath(fullfile(root,'scripts')));
addpath(genpath(fullfile(root,'models')));
addpath(fullfile(root,'data'));
toolkit=string(getenv('SATK_ROOT'));
if strlength(toolkit)==0
    homeDir=string(getenv('USERPROFILE'));
    if strlength(homeDir)==0, homeDir=string(getenv('HOME')); end
    toolkit=fullfile(homeDir,'.matlab','agentic-toolkits','simulink');
end
assert(isfolder(toolkit),'FSAE:SATK:ToolkitNotFound', ...
    'Simulink Agentic Toolkit was not found at "%s". Set SATK_ROOT or install it before rebuilding.',toolkit);
addpath(char(toolkit)); addpath(genpath(char(fullfile(toolkit,'tools'))));
gate=library.settingsLookup();
assert(~gate.found || gate.gatePass,'FSAE:Braking:LibrarySetup', ...
    'Complete custom library setup before building.');

dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary)); section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension"]
    parameters.(group)=getValue(getEntry(section,group));
end
cfg=createLapSimulationConfig(); cfg.Track.Name="braking";
scenario=createLapScenario(cfg);
config=createBrakingTestDriverConfig(parameters,scenario.Environment,cfg.Driver,scenario.Braking);

driver="BrakingTestDriverModel";
destination=fullfile(root,'models','driver',driver+'.slx');
if ~isfile(destination)
    copyTemplate('LTVMPCPathTrackingDriver',destination);
    workspace=get_param(driver,'ModelWorkspace');
    assignin(workspace,'BrakingDriverConfig',config);
    assignin(workspace,'BrakingControlSampleTime',config.ControlSampleTime);
    edit(driver,{ ...
        struct('op','configure','target','blk_11','params',struct('System','BrakingTestDriver')), ...
        struct('op','configure','target','blk_11','params',struct('Config','BrakingDriverConfig','Name','BrakingTestCore')), ...
        struct('op','configure','target','blk_6','params',struct('SampleTime','BrakingControlSampleTime')), ...
        struct('op','configure','target','blk_7','params',struct('SampleTime','BrakingControlSampleTime'))});
    evalin(workspace,'clear LTVDriverConfig LTVControlSampleTime');
    save_system(driver);
end
for dynamics=["7DOF","10DOF"]
    top="FSAE_Braking_"+dynamics;
    destination=fullfile(root,'models','top',top+'.slx');
    if ~isfile(destination)
        copyTemplate("FSAE_LTVMPC_"+dynamics,destination);
        edit(top,{struct('op','configure','target','blk_8', ...
            'params',struct('ModelName',char(driver),'Name','BrakingTestDriver'))});
        save_system(top);
    end
end
end

function copyTemplate(source,destination)
disp(model_read(char(source),'root','0'));
open_system(source); save_system(source,destination); open_system(destination);
end

function edit(model,operations)
report=model_edit(char(model),'root',jsonencode(operations),'incremental'); disp(report);
disp(model_read(char(model),'root','0'));
check=model_check(char(model),'root','["unconnected_ports","unconnected_lines"]'); disp(check);
assert(~contains(string(report),'status: partial') && ~contains(string(report),'status: error'), ...
    'FSAE:Braking:ModelEdit','Inspect model edit diagnostics.');
assert(~contains(string(check),'severity: error'),'FSAE:Braking:Connectivity','Connectivity error.');
end
