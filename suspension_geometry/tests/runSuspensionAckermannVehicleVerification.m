function report=runSuspensionAckermannVehicleVerification()
%RUNSUSPENSIONACKERMANNVEHICLEVERIFICATION Check actual 7DOF/10DOF steering outputs.
% Uses SimulationInput overrides only; the user's vehicle dictionary is read-only.
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
section=getSection(dictionary,'Design Data');
vehicle=getValue(getEntry(section,'Vehicle'));
tire=getValue(getEntry(section,'Tire'));
initial=getValue(getEntry(section,'Vehicle7DOFInitialState'));
initial.Ux=8;initial.Uy=0;initial.YawRate=0;
initial.WheelSpeed=repmat(initial.Ux/tire.EffectiveRadius.Value,4,1);
actuatorBus=getValue(getEntry(section,'ActuatorCommandBus'));
environmentBus=getValue(getEntry(section,'EnvironmentBus'));close(dictionary);
data=readSuspensionHardpoints(fullfile(root,'suspension_geometry','example_hardpoints.csv'));
data.Corners=data.Corners([1;3]);
data.Points=cellfun(@(t)t(1:9,:),data.Points([1;3]),UniformOutput=false);
data.AxisProvided=false(2,1);
profile=createSuspensionKinematicsProfile(data,(-50:2:50)',MirrorMissingCorners=true, ...
    InitialCamber_deg=[-2;-1],InitialToe_deg=[0.5;0.2]);
profile.Ackermann=calculateSuspensionAckermann(data,(-40:2:40)',MirrorMissingCorners=true, ...
    InitialCamber_deg=[-2;-1],InitialToe_deg=[0.5;0.2]);
profile.Ackermann.RuntimeTable=createSuspensionAckermannTable(profile.Ackermann);
vehicle.SuspensionKinematics=profile;
time=(0:0.04:0.20)';
request=[0;0.2;0.65;-0.2;-0.65;0];
actuator=busTimeseries(actuatorBus,time);environment=busTimeseries(environmentBus,time);
actuator.SteeringRackAngleRequest.Data=request;actuator.EnableActuation.Data(:)=true;
environment.RoadGripScale.Data(:)=1;environment.RoadMuLimit.Data(:)=2;
environment.AirDensity.Data(:)=1.225;environment.Gravity.Data(:)=9.81;
environment.EnvironmentValid.Data(:)=true;
dataset=Simulink.SimulationData.Dataset;
signal=Simulink.SimulationData.Signal;signal.Name='ActuatorCommand';signal.Values=actuator;
dataset=dataset.addElement(signal);
signal=Simulink.SimulationData.Signal;signal.Name='Environment';signal.Values=environment;
dataset=dataset.addElement(signal);
report=struct('Profile',profile,'RequestTime',time,'RequestAngle_rad',request);
lookup=profile.Ackermann.RuntimeTable;
for model=["VehiclePlant","VehiclePlant10DOF"]
    in=Simulink.SimulationInput(model);
    in=in.setVariable('Vehicle',vehicle);
    in=in.setVariable('Vehicle7DOFInitialState',initial);
    in=in.setVariable('TireSelection',struct('ModelMode',uint8(1)));
    in=in.setExternalInput(dataset);
    in=in.setModelParameter(StopTime='0.20',SolverType='Variable-step',Solver='ode15s', ...
        MaxStep='0.001',RelTol='1e-5',AbsTol='1e-7',SaveOutput='on',OutputSaveName='yout', ...
        SaveFormat='Dataset',SignalLogging='off',ReturnWorkspaceOutputs='on');
    if model=="VehiclePlant10DOF"
        info=Simulink.SimulationData.SignalLoggingInfo(Simulink.ID.getFullName('VehiclePlant10DOF:9'),21);
        info.LoggingInfo.DataLogging=true;
        logging=Simulink.SimulationData.ModelLoggingInfo(model);logging.Signals=info;
        in=in.setModelParameter('DataLoggingOverride',logging,'SignalLogging','on','SignalLoggingName','logsout');
    end
    fprintf('START Ackermann %s\n',model);stopwatch=tic;
    out=sim(in);
    state=out.yout{1}.Values;t=state.WheelSteerAngle.Time;
    actual=rows(state.WheelSteerAngle);
    command=interp1(time,request,t,'linear');
    clipped=min(lookup(end,1),max(lookup(1,1),command));
    expected=[interp1(lookup(:,1),lookup(:,2:3),clipped,'linear'),zeros(numel(t),2)];
    travel=zeros(numel(t),4);
    if model=="VehiclePlant10DOF"
        signal=out.logsout.getElement(1).Values;
        travel=interp1(signal.Time,rows(signal),t,'linear');
    end
    roll=sample(state.RollAngle,t);pitch=sample(state.PitchAngle,t);
    for k=1:numel(t)
        [~,toe]=fsaeSuspensionKinematics(travel(k,:)',roll(k),pitch(k),profile.RuntimeTable);
        expected(k,:)=expected(k,:)+toe';
    end
    error=max(abs(actual-expected),[],'all');
    assert(error<1e-8,'SuspensionGeometry:VehicleSteeringMismatch', ...
        'Actual %s steering differs from solved Ackermann curves by %.3g rad.',model,error);
    assert(any(command>lookup(end,1)) && any(command<lookup(1,1)), ...
        'SuspensionGeometry:SteeringEndStops','Both steering end stops must be exercised.');
    report.(model)=struct('Seconds',toc(stopwatch),'MaxSteeringError_rad',error, ...
        'Time',t,'ActualSteer_rad',actual,'ExpectedSteer_rad',expected);
    fprintf('PASS %s max steering error %.3g rad, %.2f seconds\n', ...
        model,error,report.(model).Seconds);
end
destination=fullfile(root,'cache','suspension_ackermann');
if ~isfolder(destination),mkdir(destination);end
save(fullfile(destination,'vehicle_steering_verification.mat'),'report');
end

function group=busTimeseries(bus,time)
group=struct;
for element=reshape(bus.Elements,1,[])
    type=element.DataType;if strcmp(type,'boolean'),type='logical';end
    group.(element.Name)=timeseries(zeros(numel(time),prod(element.Dimensions),type),time);
end
end

function values=rows(series)
values=double(squeeze(series.Data));
if size(values,1)~=numel(series.Time),values=values';end
end

function values=sample(series,time)
values=rows(series);
if isscalar(series.Time),values=repmat(values,numel(time),1);return;end
if ~isequal(series.Time,time),values=interp1(series.Time,values,time,'linear');end
end
