function report=runSuspensionAckermannControlVerification()
%RUNSUSPENSIONACKERMANNCONTROLVERIFICATION Exercise real wheel-speed estimator.
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
section=getSection(dictionary,'Design Data');vehicle=getValue(getEntry(section,'Vehicle'));
tire=getValue(getEntry(section,'Tire'));powertrain=getValue(getEntry(section,'Powertrain'));
driverBus=getValue(getEntry(section,'DriverCommandBus'));
sensorBus=getValue(getEntry(section,'SensorBus'));
powerBus=getValue(getEntry(section,'PowertrainStateBus'));close(dictionary);
lookup=suspensionAckermannParameters(vehicle);
assert(lookup(1,5)==1,'SuspensionGeometry:MissingActiveSteering','当前车辆必须已启用阿克曼曲线。');
time=(0:0.02:0.10)';request=[0;0.2;0.65;-0.2;-0.65;0];
driver=busTimeseries(driverBus,time);sensor=busTimeseries(sensorBus,time);
power=busTimeseries(powerBus,time);
driver.SteeringRackAngleRequest.Data=request;driver.DriverMode.Data(:)=uint8(2);
driver.EnableTC.Data(:)=true;
sensor.LongitudinalSpeed.Data(:)=8;sensor.LateralSpeed.Data(:)=0.4;sensor.YawRate.Data(:)=0.7;
sensor.PoseValid.Data(:)=true;sensor.IMUValid.Data(:)=true;
sensor.WheelSpeedValid.Data(:)=true;sensor.PowertrainValid.Data(:)=true;
power.BatterySOC.Data(:)=0.5;
front=vehicle.CGToFrontAxle.Value;wheelbase=vehicle.Wheelbase.Value;
x=[front;front;front-wheelbase;front-wheelbase];
y=[vehicle.TrackFront.Value;-vehicle.TrackFront.Value; ...
    vehicle.TrackRear.Value;-vehicle.TrackRear.Value]/2;
clipped=min(lookup(end,1),max(lookup(1,1),request));
angles=[interp1(lookup(:,1),lookup(:,2:3),clipped,'linear'),zeros(numel(time),2)];
ground=cos(angles).*(8-0.7*y')+sin(angles).*(0.4+0.7*x');
sensor.WheelSpeed.Data=ground/tire.EffectiveRadius.Value;
power.MotorSpeed.Data=sensor.WheelSpeed.Data*powertrain.GearRatio.Value;
dataset=Simulink.SimulationData.Dataset;
for entry={'DriverCommand',driver;'Sensor',sensor;'PowertrainState',power}'
    signal=Simulink.SimulationData.Signal;signal.Name=entry{1};signal.Values=entry{2};
    dataset=dataset.addElement(signal);
end
model='UnifiedControlVehicleController';
in=Simulink.SimulationInput(model);in=in.setVariable('Vehicle',vehicle);
in=in.setExternalInput(dataset);
info=Simulink.SimulationData.SignalLoggingInfo(Simulink.ID.getFullName('UnifiedControlVehicleController:21'),1);
info.LoggingInfo.DataLogging=true;
logging=Simulink.SimulationData.ModelLoggingInfo(model);logging.Signals=info;
in=in.setModelParameter('DataLoggingOverride',logging,'SignalLogging','on','SignalLoggingName','logsout', ...
    'StopTime','0.10','MaxStep','0.001','SaveOutput','on','SaveFormat','Dataset', ...
    'OutputSaveName','yout','ReturnWorkspaceOutputs','on');
out=sim(in);
signal=out.logsout.getElement(1).Values;t=signal.Time;actual=rows(signal);
command=interp1(time,request,t,'linear');clipped=min(lookup(end,1),max(lookup(1,1),command));
angles=[interp1(lookup(:,1),lookup(:,2:3),clipped,'linear'),zeros(numel(t),2)];
expected=cos(angles).*(8-0.7*y')+sin(angles).*(0.4+0.7*x');
error=max(abs(actual-expected),[],'all');
assert(error<1e-10,'SuspensionGeometry:GroundSpeedMismatch','轮速估计没有使用阿克曼转向曲线。');
debug=out.yout{2}.Values;
assert(~any(debug.TCActive.Data,'all'),'SuspensionGeometry:FalseTC','正常滚动不应激活牵引力控制。');
report=struct('Passed',true,'MaximumGroundSpeedError_mps',error,'TCActive',false, ...
    'Time',t,'GroundSpeed_mps',actual,'ExpectedGroundSpeed_mps',expected);
destination=fullfile(root,'cache','suspension_ackermann');
save(fullfile(destination,'control_steering_verification.mat'),'report');
fprintf('PASS control ground-speed error %.3g m/s, TC inactive\n',error);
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
