function installDriverControlSwitches()
%INSTALLDRIVERCONTROLSWITCHES Upgrade stored driver defaults and bus wiring.
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(genpath(fullfile(root,'scripts')));addpath(genpath(fullfile(root,'models')));
addpath(fullfile(root,'data'));
toolkit=string(getenv('SATK_ROOT'));
if strlength(toolkit)==0
    homeDir=string(getenv('USERPROFILE'));
    if strlength(homeDir)==0, homeDir=string(getenv('HOME')); end
    toolkit=fullfile(homeDir,'.matlab','agentic-toolkits','simulink');
end
assert(isfolder(toolkit),'FSAE:SATK:ToolkitNotFound', ...
    'Simulink Agentic Toolkit was not found at "%s". Set SATK_ROOT or install it before editing models.',toolkit);
addpath(char(toolkit));addpath(genpath(char(fullfile(toolkit,'tools'))));
gate=library.settingsLookup();
assert(~gate.found || gate.gatePass,'FSAE:Control:LibrarySetup', ...
    'Complete custom library setup before editing models.');
backupFolder=fullfile(root,'cache','control_switch_model_backups', ...
    string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
mkdir(backupFolder);
files=[fullfile(root,'models','driver','TorqueVectoringPathTrackingDriver.slx'), ...
    fullfile(root,'models','driver','AdaptiveAutocrossDriver.slx'), ...
    fullfile(root,'models','driver','LTVMPCPathTrackingDriver.slx'), ...
    fullfile(root,'models','driver','BrakingTestDriverModel.slx'), ...
    fullfile(root,'models','controller','MechanicalControlVehicleController.slx')];
for file=files
    [~,name,extension]=fileparts(file);
    copyfile(file,fullfile(backupFolder,name+extension));
end
fprintf('Control-switch model backups: %s\n',backupFolder);

model='TorqueVectoringPathTrackingDriver';
open_system(model);
disp(model_read(model,'root','0'));
assignment=Simulink.ID.getFullName([model,':5']);
operations={struct('op','configure','target','blk_5', ...
    'params',struct('AssignedSignals','EnableTV,EnableRegen'))};
if ~contains(string(get_param(assignment,'AssignedSignals')),'EnableRegen')
    operations{end+1}=struct('op','add_block','type','Constant', ...
        'name','RegenEnableConfiguration','ref','regen', ...
        'params',struct('Value','TorqueVectoringEnableRegen','OutDataTypeStr','boolean'));
    operations{end+1}=struct('op','connect','target','#regen.y1 -> blk_5.u3');
    report=model_edit(model,'root',jsonencode(operations),'incremental');
    disp(report);
    disp(model_read(model,'root','0'));
    check=model_check(model,'root','["unconnected_ports","unconnected_lines"]');
    disp(check);
    assert(~contains(string(report),'status: partial') && ...
        ~contains(string(report),'status: error'),'FSAE:Control:ModelEdit','Inspect model edit diagnostics.');
    assert(~contains(string(check),'severity: error'), ...
        'FSAE:Control:Connectivity','Driver switch connectivity error.');
end
workspace=get_param(model,'ModelWorkspace');
assignin(workspace,'TorqueVectoringEnableRegen',true);
save_system(model);

models=["AdaptiveAutocrossDriver","LTVMPCPathTrackingDriver", ...
    "BrakingTestDriverModel","MechanicalControlVehicleController"];
variables=["AADDriverConfig","LTVDriverConfig", ...
    "BrakingDriverConfig","MechanicalControlConfig"];
for index=1:numel(models)
    open_system(models(index));
    workspace=get_param(models(index),'ModelWorkspace');
    config=evalin(workspace,variables(index));
    enabled=models(index)~="BrakingTestDriverModel";
    if models(index)~="MechanicalControlVehicleController"
        config.EnableRegen=enabled;
    end
    config.Prediction.EnableRegen=enabled;
    assignin(workspace,variables(index),config);
    save_system(models(index));
end
end
