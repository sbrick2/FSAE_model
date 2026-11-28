function [next,d] = mechanicalDriverContactEstimate(body,sensor,dt,p)
%MECHANICALDRIVERCONTACTESTIMATE Estimate loads without plant force/load truth.
% The body observer is driven by IMU acceleration, not desired acceleration.
%#codegen
heading=sensor.Heading;
windX=p.WindGlobal(1)*cos(heading)+p.WindGlobal(2)*sin(heading);
windY=-p.WindGlobal(1)*sin(heading)+p.WindGlobal(2)*cos(heading);
vx=sensor.LongitudinalSpeed; vy=sensor.LateralSpeed; r=sensor.YawRate;
airX=vx-windX; airY=vy-windY;
yaw=atan2(abs(airY),abs(airX));
scale=interp1(p.AeroYawGrid,p.AeroYawScale,min(p.AeroYawGrid(end),yaw),'linear');
downforce=0.5*p.AirDensity*(airX^2+airY^2)*p.DownforceArea*scale;
front=downforce*p.DownforceFront; rear=downforce-front;
ax=0; ay=0;
if sensor.IMUValid
    ax=sensor.AccelX; ay=sensor.AccelY;
end
[derivative,loads,~,travel]=vehicle10DOFSuspensionDynamics(body,ax,ay, ...
    front,rear,zeros(4,1),zeros(4,1),p.SuspensionMechanics,p.DamperMap);
next=mechanicalDriverBodyStep(body,derivative,dt,p);
[camber,toe,clamped]=fsaeSuspensionKinematics(travel,body(2),body(3),p.KinematicsTable);
rack=mechanicalDriverRackFromMeanSteer(sensor.SteeringRackAngle-mean(toe(1:2)),p);
delta=fsaeWheelSteerAngles(rack,p.Wheelbase, ...
    p.TrackFront,p.AckermannRate,p.SteeringTable)+toe;
ground=cos(delta).*(vx-r*p.CornerY)+sin(delta).*(vy+r*p.CornerX);
lateral=-sin(delta).*(vx-r*p.CornerY)+cos(delta).*(vy+r*p.CornerX);
alpha=atan2(lateral,sqrt(ground.^2+p.LowSpeedEpsilon^2));
capacity=mechanicalDriverTireCapacity(alpha,camber,loads,p);
d=struct('NormalLoad',loads,'Travel',travel,'Camber',camber, ...
    'RackAngle',rack, ...
    'SteerAngle',delta,'GroundSpeed',ground,'SlipAngle',alpha, ...
    'Capacity',capacity,'KinematicsClamped',any(clamped));
end
