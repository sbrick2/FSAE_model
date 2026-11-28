function installSuspensionAckermannModels()
%INSTALLSUSPENSIONACKERMANNMODELS Restore calculated steering after model rebuilds.
% Migration uses SATK; normal GUI imports and simulations do not require SATK.
root=string(fileparts(fileparts(mfilename('fullpath'))));
assert(exist('model_edit','file')~=0,'SuspensionGeometry:Toolkit', ...
    '初始化 Simulink Agentic Toolkit 后再运行此维护脚本。');
gate=library.settingsLookup();assert(~gate.found || gate.gatePass);
models=["VehiclePlant","VehiclePlant10DOF","UnifiedControlVehicleController"];
for model=models
    folder='plant';chartName='SteeringGeometry';stateName='Steer';port=5;
    label="Steer"+newline+ ...
        " en,du: WheelAngles = fsaeWheelSteerAngles(RackAngle, Wheelbase, TrackFront, AckermannRate, SteeringTable);";
    if model=="UnifiedControlVehicleController"
        folder='controller';chartName='WheelGroundSpeedEstimator';stateName='Estimate';port=10;
        label="Estimate"+newline+ ...
            " en,du: GroundSpeed = fsaeWheelLongitudinalSpeed(Ux, Uy, YawRate, fsaeWheelSteerAngles(RackAngle, Wheelbase, TrackFront, AckermannRate, SteeringTable), FrontDistance, Wheelbase, TrackFront, TrackRear);";
    end
    file=fullfile(root,'models',folder,model+'.slx');wasLoaded=bdIsLoaded(model);
    load_system(file);
    assert(strcmp(get_param(model,'Dirty'),'off'),'SuspensionGeometry:UnsavedModel', ...
        '模型 %s 有未保存修改，请先保存后再执行维护。',model);
    chartPath=find_system(model,'SearchDepth',1,'Name',chartName);
    assert(isscalar(chartPath),'SuspensionGeometry:SteeringChart','找不到唯一的转向计算模块。');
    chartPath=chartPath{1};scope=id(chartPath);
    chart=sfroot().find('-isa','Stateflow.Chart','Path',chartPath);
    state=chart.find('-isa','Stateflow.State','Name',stateName);
    assert(isscalar(state),'SuspensionGeometry:SteeringState','找不到唯一的转向计算状态。');
    data=chart.find('-isa','Stateflow.Data','Name','SteeringTable');
    constant=find_system(model,'SearchDepth',1,'Name','CalculatedSteeringTable');
    current=~isempty(data) && strcmp(state.LabelString,char(label)) && ~isempty(constant);
    if current
        current=strcmp(get_param(constant{1},'Value'),'suspensionAckermannParameters(Vehicle)');
        ports=get_param(chartPath,'PortConnectivity');
        current=current && numel(ports)>=port && ...
            ports(port).SrcBlock==get_param(constant{1},'Handle');
    end
    if ~current
        backupFolder=fullfile(root,'cache','suspension_ackermann','backups');
        if ~isfolder(backupFolder),mkdir(backupFolder);end
        copyfile(file,fullfile(backupFolder,model+'_before_'+ ...
            string(datetime('now',Format='yyyyMMdd_HHmmss_SSS'))+'.slx'));
        disp(model_read(char(file),'root','0'));
        disp(model_read(char(file),char(scope),'0'));
        if isempty(data)
            ops = { ...
                struct('op','add_block','type','Data','ref','steeringTable', ...
                    'params',containers.Map({'Name','Scope','DataType','Props.Array.Size'}, ...
                    {'SteeringTable','Input','double','-1'})), ...
                struct('op','configure','target',"sf_"+extractAfter(scope,'blk_')+":"+string(state.SSIdNumber), ...
                    'params',struct('LabelString',char(label)))};
        else
            ops = {struct('op','configure','target',"sf_"+extractAfter(scope,'blk_')+":"+string(state.SSIdNumber), ...
                'params',struct('LabelString',char(label)))};
        end
        edit(file,scope,ops);
        disp(model_check(char(file),char(scope),'["stateflow_lint"]'));
        if isempty(constant)
            source="#table";
            ops = { ...
                struct('op','add_block','type','Constant','name','CalculatedSteeringTable', ...
                    'ref','table','params',struct('Value','suspensionAckermannParameters(Vehicle)')), ...
                struct('op','connect','target',source+".y1 -> "+scope+".u"+port)};
        else
            source=id(constant{1});
            ops = { ...
                struct('op','configure','target',source, ...
                    'params',struct('Value','suspensionAckermannParameters(Vehicle)')), ...
                struct('op','connect','target',string(source)+".y1 -> "+scope+".u"+port)};
        end
        edit(file,'root',ops);
        disp(model_read(char(file),char(scope),'0'));
        check=model_check(char(file),'root','["all"]');disp(check);
        assert(~contains(string(check),'status: has_errors'), ...
            'SuspensionGeometry:Connectivity','阿克曼转向接线检查失败。');
        save_system(model);
    end
    if ~wasLoaded,close_system(model,0);end
end
end

function edit(file,scope,ops)
response=model_edit(char(file),char(scope),jsonencode(ops),'incremental');disp(response);
if contains(string(response),'status: partial') || contains(string(response),'status: error')
    disp(model_read(char(file),char(scope),'0'));
    disp(model_check(char(file),char(scope),'["all"]'));
    error('SuspensionGeometry:ModelEdit','原生模型编辑未完成，请检查输出。');
end
end

function value=id(block)
value='blk_'+extractAfter(string(Simulink.ID.getSID(block)),':');
end
