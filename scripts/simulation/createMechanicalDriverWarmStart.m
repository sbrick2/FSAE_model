function seed=createMechanicalDriverWarmStart(track,p,result,options)
%CREATEMECHANICALDRIVERWARMSTART Seed a new NLP from a completed physical lap.
% This approximate trajectory is never marked as an accepted optimization.
arguments
    track (1,1) struct
    p (1,1) struct
    result (1,1) struct
    options.NodeDistance (1,1) double {mustBePositive} = 4
    options.NumberOfLaps (1,1) double {mustBeInteger,mustBePositive} = 1
end
assert(result.Meta.Valid && result.Meta.Completed, ...
    'FSAE:MechanicalDriver:InvalidWarmStart','Use a valid completed lap to seed planning.');
s=mechanicalDriverShootingNodes(track,options.NodeDistance,options.NumberOfLaps);
progress=cummax(double(result.Track.EventDistance(:)));
[progress,indices]=unique(progress,'stable');
assert(numel(progress)>=2,'FSAE:MechanicalDriver:WarmStartProgress', ...
    'The warm-start lap must have increasing physical track progress.');
t=double(result.Time(:));
sampleTime=interp1(progress,t(indices),s,'linear','extrap');
source=(0:numel(track.X)-1)*track.SampleDistance;
local=s;
if track.IsClosed,local=mod(s,track.Length);end
heading=interp1(source,unwrap(track.Heading),local,'linear','extrap');
centerX=interp1(source,track.X,local,'linear','extrap');
centerY=interp1(source,track.Y,local,'linear','extrap');
vehicleX=sample(result.Vehicle.X,s);vehicleY=sample(result.Vehicle.Y,s);
psi=sample(unwrap(double(result.Vehicle.Psi)),s);
x=zeros(22,numel(s));
x(1,:)=-sin(heading).*(vehicleX-centerX)+cos(heading).*(vehicleY-centerY);
x(2,:)=atan2(sin(psi-heading),cos(psi-heading));
x(3,:)=sample(result.Vehicle.Uy,s);x(4,:)=sample(result.Vehicle.YawRate,s);
x(5,:)=max(0,sample(result.Vehicle.Ux,s));x(6,:)=s;
heave=zeros(size(t));
if isfield(result.Vehicle,'VerticalPosition') && ~isempty(result.Vehicle.VerticalPosition)
    heave=double(result.Vehicle.VerticalPosition(:));
end
body=[heave,double(result.Vehicle.RollAngle(:)),double(result.Vehicle.PitchAngle(:))];
for j=1:3
    x(6+j,:)=sample(body(:,j),s);
    x(9+j,:)=sample(gradient(body(:,j),t),s);
end
x(13:16,:)=sample(result.Powertrain.MotorTorqueActual,s);
x(17,:)=sample(result.Battery.SOC,s);
% The sensor reports the mean of the actual front-wheel angles, including
% suspension toe. Planning state 18 is the equivalent steering input.
meanSteer=sample(result.Sensor.SteeringRackAngle,s);
for j=1:numel(s)
    travel=-p.BodyCornerMap*x(7:9,j);
    [~,toe]=fsaeSuspensionKinematics(travel,x(8,j),x(9,j),p.KinematicsTable);
    x(18,j)=mechanicalDriverRackFromMeanSteer(meanSteer(j)-mean(toe(1:2)),p);
end
% Native rate-limited motor feedback is also the predictor's previous
% applied-command state. Targets before slip protection are controls only.
x(19:22,:)=x(13:16,:);
midpoint=(s(1:end-1)+s(2:end))/2;
netForce=double(result.Powertrain.MotorTorqueActual)*p.GearProduct/p.TireRadius- ...
    double(result.Actuator.FrictionBrakeTorqueRequest)/p.TireRadius;
if numel(p.ControlScale)==6
    activeBrakes=p.BrakeMaxTorque>1e-9;
    if any(activeBrakes)
        brakeMatrix=double(result.Actuator.FrictionBrakeTorqueRequest(:,activeBrakes));
        fraction=mean(brakeMatrix./p.BrakeMaxTorque(activeBrakes).',2);
    else
        fraction=zeros(numel(result.Time),1);
    end
    u=[sample(result.Driver.SteeringRackAngleRequest,midpoint); ...
        sample(result.Actuator.MotorTorqueRequest,midpoint);sample(fraction,midpoint)];
else
    u=[sample(result.Driver.SteeringRackAngleRequest,midpoint); ...
        sample(sum(netForce,2),midpoint);sample(-netForce*p.CornerY,midpoint)];
end
seed=struct('Station',s,'State',x,'Control',u, ...
    'Interval',max(0.001,diff(sampleTime)),'Accepted',false, ...
    'SourceLapTime',result.Metrics.LapTime);

    function values=sample(data,query)
        data=double(data);
        values=interp1(progress,data(indices,:),query(:),'linear','extrap').';
    end
end
