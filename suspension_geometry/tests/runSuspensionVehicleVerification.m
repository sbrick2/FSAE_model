function report = runSuspensionVehicleVerification(options)
%RUNSUSPENSIONVEHICLEVERIFICATION Simulate both wrappers with real road inputs.
arguments
    options.DiagnosticOnly (1,1) logical = false
    options.Models (:,1) string {mustBeMember(options.Models,["VehiclePlant10DOF","VehiclePlant"])} = ["VehiclePlant10DOF";"VehiclePlant"]
end
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(fullfile(root,'scripts','initialization')); initProject();
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
section=getSection(dictionary,'Design Data');
vehicle=getValue(getEntry(section,'Vehicle'));
suspension=getValue(getEntry(section,'Vehicle10DOFSuspension'));
tire=getValue(getEntry(section,'Tire'));
initial=getValue(getEntry(section,'Vehicle7DOFInitialState'));
initial.Ux=8; initial.Uy=0; initial.YawRate=0;
initial.WheelSpeed=repmat(initial.Ux/tire.EffectiveRadius.Value,4,1);
actuatorBus=getValue(getEntry(section,'ActuatorCommandBus'));
environmentBus=getValue(getEntry(section,'EnvironmentBus')); close(dictionary);
data=readSuspensionHardpoints(fullfile(root,'suspension_geometry','example_hardpoints.csv'));
data.Corners=data.Corners([1;3]);
data.Points=cellfun(@(t)t(1:9,:),data.Points([1;3]),UniformOutput=false);
data.AxisProvided=false(2,1);
suspensionProfile=createSuspensionKinematicsProfile(data,(-50:2:50)', ...
    MirrorMissingCorners=true,InitialCamber_deg=[-2;-1],InitialToe_deg=[0.5;0.2]);
time=[0;0.02;0.04;0.06;0.10;0.14;0.18;0.20];
road=zeros(numel(time),4); road(3:6,:)=[0.015 0.003 0.001 0.008; ...
    0.06 -0.06 0.008 0.004;0.015 0.003 0.001 0.008;0.005 0.001 0 0.002];
actuator=busTimeseries(actuatorBus,time); environment=busTimeseries(environmentBus,time);
actuator.EnableActuation.Data(:)=true;
environment.RoadHeight.Data=road;
environment.RoadGripScale.Data(:)=1; environment.RoadMuLimit.Data(:)=2;
environment.AirDensity.Data(:)=1.225; environment.Gravity.Data(:)=9.81;
environment.EnvironmentValid.Data(:)=true; environment.EnableRoadDisturbance.Data(:)=true;
dataset=Simulink.SimulationData.Dataset;
signal=Simulink.SimulationData.Signal; signal.Name='ActuatorCommand'; signal.Values=actuator;
dataset=dataset.addElement(signal);
signal=Simulink.SimulationData.Signal; signal.Name='Environment'; signal.Values=environment;
dataset=dataset.addElement(signal);
report=struct('Profile',suspensionProfile,'RoadTime',time,'RoadHeight_m',road);
for name=reshape(options.Models,1,[])
    enabled=vehicle; enabled.SuspensionKinematics=suspensionProfile;
    disabled=enabled; disabled.SuspensionKinematics.Enabled=false;
    before=fullfile(root,'cache','suspension_geometry','backups',name+'_before_kinematics.slx');
    open_system(before); [~,baselineName]=fileparts(before);
    if ~options.DiagnosticOnly
        original=simulate(baselineName,vehicle,dataset,initial);
        off=simulate(name,disabled,dataset,initial);
    end
    on=simulate(name,enabled,dataset,initial);
    actual=on.yout{1}.Values;
    t=actual.WheelSteerAngle.Time;
    gamma=sample(actual.CamberAngle,t); steer=sample(actual.WheelSteerAngle,t);
    bodyRoll=sample(actual.RollAngle,t); bodyPitch=sample(actual.PitchAngle,t);
    if name=="VehiclePlant10DOF"
        x=[suspension.CGToFrontAxle suspension.CGToFrontAxle ...
            suspension.CGToFrontAxle-suspension.Wheelbase suspension.CGToFrontAxle-suspension.Wheelbase];
        y=[suspension.TrackFront -suspension.TrackFront suspension.TrackRear -suspension.TrackRear]/2;
        reconstructed=interp1(time,road,t)-sample(actual.VerticalPosition,t)-bodyRoll*y+bodyPitch*x;
        logged=on.logsout.getElement(1).Values;
        travel=interp1(logged.Time,rows(logged),t);
        fprintf('TRAVEL reconstruction error=%.12g m\n',max(abs(travel-reconstructed),[],'all'));
    else
        travel=zeros(numel(t),4);
    end
    expectedGamma=zeros(size(gamma)); expectedSteer=zeros(size(steer)); flags=false(size(gamma));
    for k=1:numel(t)
        [g,s,c]=fsaeSuspensionKinematics(travel(k,:)', ...
            bodyRoll(k),bodyPitch(k),suspensionProfile.RuntimeTable);
        expectedGamma(k,:)=g'; expectedSteer(k,:)=s'; flags(k,:)=c';
    end
    camberError=max(abs(gamma-expectedGamma),[],'all');
    steerError=max(abs(steer-expectedSteer),[],'all');
    destination=fullfile(root,'suspension_geometry','results','vehicle_integration');
    if ~isfolder(destination), mkdir(destination); end
    save(fullfile(destination,name+'_lookup_diagnostics.mat'),'on','travel','expectedGamma', ...
        'expectedSteer','gamma','steer','camberError','steerError','suspensionProfile');
    fprintf('LOOKUP %s camberError=%.12g steerError=%.12g\n',name,camberError,steerError);
    disp([gamma(1,:);expectedGamma(1,:);steer(1,:);expectedSteer(1,:)]);
    if options.DiagnosticOnly, report=struct('CamberError',camberError,'SteerError',steerError); return; end
    assert(camberError<1e-8 && steerError<1e-8,'Lookup differs from the reference geometry.');
    offActual=off.yout{1}.Values; originalActual=original.yout{1}.Values;
    baselineDifference=0;
    for field=string(fieldnames(originalActual))'
        old=originalActual.(field); current=offActual.(field);
        delta=rows(current)-sample(old,current.Time);
        baselineDifference=max(baselineDifference,max(abs(delta),[],'all'));
    end
    assert(baselineDifference<1e-8,'Disabled geometry changed the historical vehicle outputs.');
    tireDifference=max(abs(rows(actual.TireFy)-sample(offActual.TireFy,actual.TireFy.Time)),[],'all');
    assert(tireDifference>1e-4,'Geometry did not affect the real tire-force path.');
    entry=struct('Time',t,'Travel_m',travel,'Camber_rad',gamma,'Steer_rad',steer, ...
        'CamberError_rad',camberError,'SteerError_rad',steerError, ...
        'DisabledBaselineDifference',baselineDifference,'MaximumTireFyDifference_N',tireDifference, ...
        'ClampedSamples',sum(flags,1));
    report.(name)=entry;
    save(fullfile(destination,name+'_verification.mat'),'entry','suspensionProfile');
    close_system(name,0); close_system(baselineName,0);
end
destination=fullfile(root,'suspension_geometry','results','vehicle_integration');
if ~isfolder(destination), mkdir(destination); end
save(fullfile(destination,'verification.mat'),'report','suspensionProfile');
if ~isfield(report,'VehiclePlant10DOF'), disp(report); return; end
fig=figure(Visible='off'); cleanup=onCleanup(@()delete(fig));
layout=tiledlayout(fig,3,1);
r=report.VehiclePlant10DOF;
nexttile; plot(r.Time,r.Travel_m*1000); ylabel('Travel / mm'); grid on;
nexttile; plot(r.Time,rad2deg(r.Camber_rad)); ylabel('Tire inclination / deg'); grid on;
nexttile; plot(r.Time,rad2deg(r.Steer_rad)); ylabel('Wheel steering / deg'); xlabel('Time / s'); grid on;
legend('FL','FR','RL','RR'); title(layout,'Suspension geometry in VehiclePlant10DOF');
exportgraphics(fig,fullfile(destination,'dynamic_lookup.png'),Resolution=160);
disp(report.VehiclePlant10DOF);
if isfield(report,'VehiclePlant'), disp(report.VehiclePlant); end
end

function output = simulate(model,vehicle,dataset,initial)
fprintf('START %s profile=%d\n',model,isfield(vehicle,'SuspensionKinematics') && vehicle.SuspensionKinematics.Enabled);
stopwatch=tic;
input=Simulink.SimulationInput(model);
input=input.setVariable('Vehicle',vehicle);
input=input.setVariable('Vehicle7DOFInitialState',initial);
input=input.setVariable('TireSelection',struct('ModelMode',uint8(1)));
input=input.setExternalInput(dataset);
input=input.setModelParameter(StopTime='0.20',SolverType='Variable-step', ...
    Solver='ode15s',MaxStep='0.001',RelTol='1e-5',AbsTol='1e-7',SaveOutput='on',OutputSaveName='yout', ...
    SaveFormat='Dataset',SignalLogging='off',ReturnWorkspaceOutputs='on');
if string(model)=="VehiclePlant10DOF"
    open_system(model);
    info=Simulink.SimulationData.SignalLoggingInfo(Simulink.ID.getFullName('VehiclePlant10DOF:9'),21);
    info.LoggingInfo.DataLogging=true;
    override=Simulink.SimulationData.ModelLoggingInfo(model);
    override.Signals=info;
    input=input.setModelParameter('DataLoggingOverride',override,'SignalLogging','on','SignalLoggingName','logsout');
end
monitor=timer(ExecutionMode='fixedSpacing',Period=20,TimerFcn=@(~,~)printProgress(model));
cleanup=onCleanup(@()closeMonitor(monitor)); start(monitor);
output=sim(input);
fprintf('FINISH %s elapsed=%.2fs\n',model,toc(stopwatch));
end

function closeMonitor(monitor)
stop(monitor); delete(monitor);
end

function printProgress(model)
if bdIsLoaded(model)
    fprintf('PROGRESS %s t=%s status=%s\n',model, ...
        string(get_param(model,'SimulationTime')),get_param(model,'SimulationStatus'));
end
end

function group = busTimeseries(bus,time)
group=struct;
for element=reshape(bus.Elements,1,[])
    type=element.DataType;
    if strcmp(type,'boolean'), type='logical'; end
    values=zeros(numel(time),prod(element.Dimensions),type);
    series=timeseries(values,time);
    if ~isempty(element.Unit), series.DataInfo.Units=element.Unit; end
    group.(element.Name)=series;
end
end

function values = rows(series)
values=double(squeeze(series.Data));
if size(values,1)~=numel(series.Time), values=values'; end
end

function values = sample(series,time)
data=rows(series);
if isequal(series.Time,time), values=data; return; end
if isscalar(series.Time), values=repmat(data,numel(time),1); return; end
[sourceTime,indices]=unique(series.Time,'last');
values=interp1(sourceTime,data(indices,:),time,'linear','extrap');
end
