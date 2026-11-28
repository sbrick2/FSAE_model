function installSuspensionKinematicsModels()
%INSTALLSUSPENSIONKINEMATICSMODELS Idempotent SATK migration of vehicle wrappers.
% Only needed when rebuilding the plant wrappers. Runtime uses standard
% lookup/math blocks and has no dependency on the agent toolkit.
%#ok<*AGROW> Bounded lists are assembled once per migration, outside simulation.
root=string(fileparts(fileparts(mfilename('fullpath'))));
assert(exist('model_edit','file')~=0,'SuspensionGeometry:Toolkit', ...
    '初始化 Simulink Agentic Toolkit 后再运行此维护脚本。');
gate=library.settingsLookup(); assert(~gate.found || gate.gatePass);
for model=["VehiclePlant10DOF","VehiclePlant"]
    file=fullfile(root,'models','plant',model+'.slx'); open_system(file);
    disp(model_read(char(file),'root','0'));
    if getSimulinkBlockHandle(model+'/WheelSteerWithSuspension')~=-1
        upgradeExpressions(model,file);
        if model=="VehiclePlant10DOF"
            target='blk_9.y21 -> '+id(getSimulinkBlockHandle(model+'/SuspensionKinematics'))+'.u1';
            edit(model,'root',{struct('op','configure','target',target, ...
                'params',struct('Name','SuspensionDeflection','DataLogging','on'))});
        end
        disp(model_check(char(file),'root','["all"]'));
        save_system(model); close_system(model); continue
    end
    backupFolder=fullfile(root,'cache','suspension_geometry','backups');
    if ~isfolder(backupFolder), mkdir(backupFolder); end
    backup=fullfile(backupFolder,model+'_before_kinematics.slx');
    if ~isfile(backup), copyfile(file,backup); end
    existing=getSimulinkBlockHandle(model+'/SuspensionKinematics');
    if existing~=-1
        edit(model,'root',{struct('op','delete','target',id(existing))});
    end
    interface=struct('inputs',{{'Travel','Roll','Pitch','Enabled'}}, ...
        'outputs',{{'Camber','SteerCorrection','RangeClamped'}});
    edit(model,'root',{struct('op','create_subsystem','name','SuspensionKinematics', ...
        'ref','kinematics','interface',interface)});
    scope=id(getSimulinkBlockHandle(model+'/SuspensionKinematics'));
    disp(model_read(char(file),scope,'0'));
    buildLookup(model,scope);
    wireWrapper(model,scope);
    disp(model_read(char(file),'root','0'));
    check=model_check(char(file),'root','["all"]'); disp(check);
    assert(~contains(string(check),'status: has_errors'), ...
        'SuspensionGeometry:Connectivity','整车模型连接检查失败。');
    save_system(model); close_system(model);
end
installSuspensionAckermannModels();
end

function buildLookup(model,scope)
subsystem=Simulink.ID.getFullName(model+":"+extractAfter(string(scope),'blk_'));
ports=find_system(subsystem,'SearchDepth',1,'BlockType','Inport');
outputs=find_system(subsystem,'SearchDepth',1,'BlockType','Outport');
in=cell(1,4); out=cell(1,3);
for k=1:numel(ports), in{str2double(get_param(ports{k},'Port'))}=id(ports{k}); end
for k=1:numel(outputs), out{str2double(get_param(outputs{k},'Port'))}=id(outputs{k}); end
ops={};
ops{end+1}=add('Demux','WheelTravel','travel',struct('Outputs','4'));
ops{end+1}=connect(in{1}+'.y1 -> #travel.u1');
ops{end+1}=add('Mux','CamberVector','camberVector',struct('Inputs','4'));
ops{end+1}=add('Mux','SteerVector','steerVector',struct('Inputs','4'));
ops{end+1}=add('Mux','RangeVector','rangeVector',struct('Inputs','4'));
for kind={'Camber','Steer','Range'}
    ref=lower(string(kind{1}))+'Gate';
    ops{end+1}=add('Product',string(kind{1})+'Enable',ref,struct('Inputs','**'));
    vector=lower(string(kind{1}))+'Vector';
    ops{end+1}=connect('#'+vector+'.y1 -> #'+ref+'.u1');
    ops{end+1}=connect(in{4}+'.y1 -> #'+ref+'.u2');
end
ops{end+1}=add('DataTypeConversion','ClampFlags','flags',struct('OutDataTypeStr','boolean'));
ops{end+1}=connect('#camberGate.y1 -> '+out{1}+'.u1');
ops{end+1}=connect('#steerGate.y1 -> '+out{2}+'.u1');
ops{end+1}=connect('#rangeGate.y1 -> #flags.u1');
ops{end+1}=connect('#flags.y1 -> '+out{3}+'.u1');
ops{end+1}=add('Constant','MinimumTravel','minimum', ...
    struct('Value','min(suspensionKinematicsColumn(Vehicle,1))'));
ops{end+1}=add('Constant','MaximumTravel','maximum', ...
    struct('Value','max(suspensionKinematicsColumn(Vehicle,1))'));
side=[1 -1 1 -1]; names=["FL","FR","RL","RR"];
for wheel=1:4
    prefix=names(wheel); gamma=prefix+'Camber'; delta=prefix+'Toe'; angles=prefix+'Angles';
    params=struct('BreakpointsForDimension1','suspensionKinematicsColumn(Vehicle,1)', ...
        'Table',sprintf('suspensionKinematicsColumn(Vehicle,%d)',1+wheel), ...
        'InterpMethod','Linear point-slope','ExtrapMethod','Clip');
    ops{end+1}=add('1-D Lookup Table',gamma,gamma,params);
    params.Table=sprintf('suspensionKinematicsColumn(Vehicle,%d)',5+wheel);
    ops{end+1}=add('1-D Lookup Table',delta,delta,params);
    source=string(sprintf('#travel.y%d',wheel));
    ops{end+1}=connect(source+' -> #'+gamma+'.u1');
    ops{end+1}=connect(source+' -> #'+delta+'.u1');
    ops{end+1}=add('Mux',angles,angles,struct('Inputs','4'));
    ops{end+1}=connect('#'+gamma+'.y1 -> #'+angles+'.u1');
    ops{end+1}=connect('#'+delta+'.y1 -> #'+angles+'.u2');
    ops{end+1}=connect(in{2}+'.y1 -> #'+angles+'.u3');
    ops{end+1}=connect(in{3}+'.y1 -> #'+angles+'.u4');
    % u = [outward camber, left-positive steering, body roll, body pitch].
    s=string(side(wheel));
    nx='(-('+s+')*cos(u(1))*sin(u(2)))';
    ny='(('+s+')*cos(u(1))*cos(u(2)))';
    nz='(-sin(u(1)))';
    ry='(cos(u(3))*'+ny+'-sin(u(3))*'+nz+')';
    rz='(sin(u(3))*'+ny+'+cos(u(3))*'+nz+')';
    wx='(cos(u(4))*'+nx+'+sin(u(4))*'+rz+')';
    wz='(-sin(u(4))*'+nx+'+cos(u(4))*'+rz+')';
    inclination='-('+s+')*asin(0.5*(abs('+wz+'+1)-abs('+wz+'-1)))';
    steering='atan2(-('+s+')*'+wx+',('+s+')*'+ry+')';
    refs=[prefix+'Inclination',prefix+'Steering']; expressions=[inclination,steering];
    vectors=["camberVector","steerVector"];
    for channel=1:2
        ops{end+1}=add('Fcn',refs(channel),refs(channel),struct('Expr',expressions(channel)));
        ops{end+1}=connect('#'+angles+'.y1 -> #'+refs(channel)+'.u1');
        ops{end+1}=connect('#'+refs(channel)+'.y1 -> #'+vectors(channel)+'.u'+wheel);
    end
    rangeInput=prefix+'RangeInput'; range=prefix+'OutOfRange';
    ops{end+1}=add('Mux',rangeInput,rangeInput,struct('Inputs','3'));
    ops{end+1}=connect(source+' -> #'+rangeInput+'.u1');
    ops{end+1}=connect('#minimum.y1 -> #'+rangeInput+'.u2');
    ops{end+1}=connect('#maximum.y1 -> #'+rangeInput+'.u3');
    ops{end+1}=add('Fcn',range,range,struct('Expr','(u(1)<u(2)) || (u(1)>u(3))'));
    ops{end+1}=connect('#'+rangeInput+'.y1 -> #'+range+'.u1');
    ops{end+1}=connect('#'+range+'.y1 -> #rangeVector.u'+wheel);
end
edit(model,scope,ops,'full');
end

function upgradeExpressions(model,file)
scope=id(getSimulinkBlockHandle(model+'/SuspensionKinematics'));
disp(model_read(char(file),char(scope),'0'));
ops={};
for wheel=["FL","FR","RL","RR"]
    block=getSimulinkBlockHandle(model+'/SuspensionKinematics/'+wheel+'Inclination');
    expression=string(get_param(block,'Expr'));
    if contains(expression,'asin(min(1,max(-1,')
        prefix=extractBefore(expression,'asin');
        wz=extractAfter(expression,'asin(min(1,max(-1,');
        wz=extractBefore(wz,strlength(wz)-2);
        expression=prefix+'asin(0.5*(abs('+wz+'+1)-abs('+wz+'-1)))';
        ops{end+1}=struct('op','configure','target',id(block),'params',struct('Expr',expression));
    end
end
if ~isempty(ops), edit(model,scope,ops); end
end

function wireWrapper(model,scope)
ops={add('Constant','SuspensionProfileEnable','enable', ...
    struct('Value','suspensionKinematicsEnabled(Vehicle)')), ...
    add('Sum','WheelSteerWithSuspension','steering',struct('Inputs','++')), ...
    add('Terminator','SuspensionRangeFlags','flags')};
if model=="VehiclePlant10DOF"
    steering="blk_94"; travel="blk_9.y21"; roll="blk_9.y15"; pitch="blk_9.y16";
    ops{end+1}=add('Terminator','LegacyCoreCamber','legacy');
    ops{end+1}=connect('blk_9.y20 -> #legacy.u1');
else
    steering="blk_83"; travel="blk_22.y1"; roll="blk_62.y1"; pitch="blk_63.y1";
end
travelConnection=connect(travel+' -> '+scope+'.u1');
if model=="VehiclePlant10DOF"
    travelConnection.params=struct('Name','SuspensionDeflection','DataLogging','on');
end
ops=[ops,{travelConnection,connect(roll+' -> '+scope+'.u2'), ...
    connect(pitch+' -> '+scope+'.u3'),connect('#enable.y1 -> '+scope+'.u4'), ...
    connect(string(steering)+'.y1 -> #steering.u1'),connect(scope+'.y2 -> #steering.u2'), ...
    connect('#steering.y1 -> blk_9.u4',struct('Name','WheelSteerAngle')), ...
    connect('#steering.y1 -> blk_26.u14'), ...
    connect(scope+'.y1 -> blk_11.u3',struct('Name','CamberAngle')), ...
    connect(scope+'.y1 -> blk_26.u18'),connect(scope+'.y3 -> #flags.u1')}];
edit(model,'root',ops);
end

function edit(model,scope,ops,layout)
if nargin<4, layout='incremental'; end
root=string(fileparts(fileparts(mfilename('fullpath'))));
file=fullfile(root,'models','plant',model+'.slx');
response=model_edit(char(file),char(scope),jsonencode(ops),layout); disp(response);
if contains(string(response),'status: partial') || contains(string(response),'status: error')
    disp(model_read(char(file),char(scope),'0'));
    disp(model_check(char(file),char(scope),'["all"]'));
    error('SuspensionGeometry:ModelEdit','原生模型编辑未完成，请检查输出。');
end
end

function operation = add(type,name,ref,params)
operation=struct('op','add_block','type',type,'name',name,'ref',ref);
if nargin>3, operation.params=params; end
end

function operation = connect(target,params)
operation=struct('op','connect','target',target);
if nargin>1, operation.params=params; end
end

function value = id(block)
value='blk_'+extractAfter(string(Simulink.ID.getSID(block)),':');
end
