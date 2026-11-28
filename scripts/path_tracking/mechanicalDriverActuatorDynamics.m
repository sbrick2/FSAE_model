function [dx,d] = mechanicalDriverActuatorDynamics(x,u,curvature,pathHeading,p,actuatorInterval,integrateRamp)
%MECHANICALDRIVERDYNAMICS Nonlinear double-track model with executable inputs.
% x: ey, epsi, vy, r, vx, station, body[heave roll pitch zdot phidot
% thetadot], four actual motor torques, SOC, actual rack angle, four previous
% motor commands (22 states). The native plant applies rate-limited commands
% directly; MotorResponseTime sets their slew limit in the controller.
% u: rack angle, four motor torque targets and common hydraulic pressure.
% The suspension and tire equations share the plant's numeric parameters.
%#codegen
vx=x(5); vy=x(3); r=x(4); body=x(7:12);
heading=pathHeading+x(2);
windX=p.WindGlobal(1)*cos(heading)+p.WindGlobal(2)*sin(heading);
windY=-p.WindGlobal(1)*sin(heading)+p.WindGlobal(2)*cos(heading);
relativeX=vx-windX; relativeY=vy-windY;
airSpeed=hypot(relativeX,relativeY);
yaw=atan2(abs(relativeY),abs(relativeX));
yawScale=interp1(p.AeroYawGrid,p.AeroYawScale, ...
    min(p.AeroYawGrid(end),yaw),'linear');
dynamicPressure=0.5*p.AirDensity*airSpeed^2;
downforce=dynamicPressure*p.DownforceArea*yawScale;
frontDownforce=downforce*p.DownforceFront;
rearDownforce=downforce-frontDownforce;
% Load evaluation does not use plant normal-load/force truth.
[~,fz,~,travel]=vehicle10DOFSuspensionDynamics(body,0,0, ...
    frontDownforce,rearDownforce,zeros(4,1),zeros(4,1), ...
    p.SuspensionMechanics,p.DamperMap);
[gamma,toe,clamped]=fsaeSuspensionKinematics(travel,body(2),body(3),p.KinematicsTable);
delta=fsaeWheelSteerAngles(x(18),p.Wheelbase,p.TrackFront,p.AckermannRate,p.SteeringTable)+toe;
localX=vx-r*p.CornerY; localY=vy+r*p.CornerX;
ground=cos(delta).*localX+sin(delta).*localY;
lateral=-sin(delta).*localX+cos(delta).*localY;
alpha=atan2(lateral,sqrt(ground.^2+p.LowSpeedEpsilon^2));
capacity=mechanicalDriverTireCapacity(alpha,gamma,fz,p);
motorSpeed=ground*p.GearRatio/p.TireRadius;
wheelStates=numel(x)==26;
if wheelStates,motorSpeed=x(23:26)*p.GearRatio;end
a=mechanicalDriverActuatorCommand(u,capacity,motorSpeed,x(19:22), ...
    x(17),actuatorInterval,p);
slipLimited=false(4,1);
if wheelStates
    [a.MotorTorque,a.BrakeTorque,~,~,slipLimited]=mechanicalDriverSlipProtection( ...
        a.MotorTorque,a.BrakeTorque,x(23:26),ground,fz,true(4,1),p,p.EnableTC);
end
appliedTorque=x(13:16);
if nargin>=7 && integrateRamp
    change=a.MotorTorque-x(13:16);
    rampTime=min(actuatorInterval,abs(change)/max(p.TorqueRate,1e-9));
    rampTime(slipLimited)=0;
    appliedTorque=a.MotorTorque-0.5*change.*rampTime/max(actuatorInterval,1e-9);
end
demand=appliedTorque*p.GearProduct/p.TireRadius-a.BrakeTorque/p.TireRadius;
if wheelStates
    % Native WheelSlipKinematics regularizes by ground speed, not by the
    % larger of ground/peripheral speeds used for the controller's TC ratio.
    kappa=(p.TireRadius*x(23:26)-ground)./sqrt(ground.^2+p.LowSpeedEpsilon^2);
    [fx,fy]=evaluateTireMF62(kappa,alpha,gamma,max(0,fz), ...
        p.RoadGrip,p.RoadMu,p.TireProfile);
else
    [fx,fy,~,kappa]=mechanicalDriverWheelForces(demand,alpha,gamma,fz,p);
end
bodyFx=cos(delta).*fx-sin(delta).*fy;
bodyFy=sin(delta).*fx+cos(delta).*fy;
drag=dynamicPressure*p.DragArea;
regularizedAirSpeed=sqrt(airSpeed^2+p.AeroSpeedEpsilon^2);
dragX=drag*relativeX/regularizedAirSpeed;
dragY=drag*relativeY/regularizedAirSpeed;
ax=(sum(bodyFx)-dragX)/p.Mass;
ay=(sum(bodyFy)-dragY)/p.Mass;
yawMoment=sum(p.CornerX.*bodyFy-p.CornerY.*bodyFx);
[bodyDerivative,~,~,~,~,~]=vehicle10DOFSuspensionDynamics(body,ax,ay, ...
    frontDownforce,rearDownforce,zeros(4,1),zeros(4,1), ...
    p.SuspensionMechanics,p.DamperMap);
stationSpeed=(vx*cos(x(2))-vy*sin(x(2)))/max(0.2,1-curvature*x(1));
motorDerivative=(a.MotorTorque-x(13:16))/max(actuatorInterval,0.001);
motorDerivative=min(p.TorqueRate,max(-p.TorqueRate,motorDerivative));
actualPower=sum(max(appliedTorque.*motorSpeed,0))/p.InverterEfficiency+ ...
    sum(min(appliedTorque.*motorSpeed,0))*p.InverterEfficiency;
baseDerivative=[vx*sin(x(2))+vy*cos(x(2));r-curvature*stationSpeed; ...
    ay-vx*r;yawMoment/p.YawInertia;ax+vy*r;stationSpeed; ...
    bodyDerivative;motorDerivative;-actualPower/p.BatteryEnergy;0; ...
    (a.MotorTorque-x(19:22))/max(actuatorInterval,0.001)];
wheelResidual=max(max(abs(demand-fx)),p.Mass*p.Gravity*a.ConstraintViolation);
if wheelStates
    signedBrake=a.BrakeTorque.*tanh(p.TireRadius*x(23:26)/p.LowSpeedEpsilon);
    rotation=(appliedTorque*p.GearProduct-signedBrake-fx*p.TireRadius)/p.WheelInertia;
    dx=[baseDerivative;rotation];
    % Torque/force mismatch now accelerates a real wheel state. Guard the
    % stable longitudinal slip branch instead of treating inertia as error.
    peripheral=x(23:26)*p.TireRadius;
    controlSlip=(peripheral-ground)./max(p.LowSpeedEpsilon,max(abs(peripheral),abs(ground)));
    slipExcess=abs(controlSlip)/0.25-1;
    slipExcess(fz<p.MinimumNormalLoad)=0;
    wheelResidual=p.Mass*p.Gravity*max([0;slipExcess]);
else
    dx=baseDerivative;
end
d=struct('AccelX',ax,'AccelY',ay,'NormalLoad',fz,'ForceX',fx, ...
    'ForceY',fy,'SlipAngle',alpha,'SlipRatio',kappa,'Camber',gamma, ...
    'GroundSpeed',ground,'SteerAngle',delta,'Capacity',capacity,'Allocation',a, ...
    'ForceResidual',sum(demand-fx),'MaximumWheelForceResidual', ...
    wheelResidual, ...
    'KinematicsClamped',any(clamped), ...
    'StationSpeed',stationSpeed);
end

