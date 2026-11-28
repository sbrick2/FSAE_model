function next = mechanicalDriverBodyStep(body,derivative,h,p)
%MECHANICALDRIVERBODYSTEP Nonlinear implicit midpoint suspension integration.
% Solve the actual piecewise damper force at midpoint velocity. Freezing a
% compression/rebound secant at the old velocity would introduce artificial
% jumps in the flow map when a corner velocity crosses zero.
%#codegen
oldVelocity=body(4:6);position=body(1:3);
[loads,~,~]=cornerLoads(position,oldVelocity,p);
external=p.BodyMass*derivative(4:6)-p.BodyCornerMap.'*loads;
velocity=oldVelocity+h*derivative(4:6);
for iteration=1:8
    midpointVelocity=(oldVelocity+velocity)/2;
    midpointPosition=position+h*(oldVelocity+velocity)/4;
    [loads,positionSlope,velocitySlope]=cornerLoads(midpointPosition,midpointVelocity,p);
    residual=p.BodyMass*(velocity-oldVelocity)-h*(p.BodyCornerMap.'*loads+external);
    jacobian=p.BodyMass-h*p.BodyCornerMap.'*(h*positionSlope/4+velocitySlope/2);
    correction=jacobian\residual;
    velocity=velocity-correction;
    if max(abs(correction))<1e-10,break;end
end
next=[position+h*(oldVelocity+velocity)/2;velocity];
end

function [loads,dq,dv]=cornerLoads(position,velocity,p)
wheelRate=p.SuspensionMechanics(10:13);ratio=p.SuspensionMechanics(14:17);
antiRoll=zeros(4,3);
antiRoll(:,2)=[-p.SuspensionMechanics(22)/p.TrackFront; ...
    p.SuspensionMechanics(22)/p.TrackFront;-p.SuspensionMechanics(23)/p.TrackRear; ...
    p.SuspensionMechanics(23)/p.TrackRear];
damperVelocity=-p.BodyCornerMap*velocity./ratio;
force=zeros(4,1);slope=zeros(4,1);
for wheel=1:4
    speed=min(abs(damperVelocity(wheel)),p.DamperMap(end,1));
    segment=1;
    for j=2:size(p.DamperMap,1)-1
        if speed>=p.DamperMap(j,1),segment=j;end
    end
    column=2;direction=1;
    if damperVelocity(wheel)<0,column=3;direction=-1;end
    gradient=(p.DamperMap(segment+1,column)-p.DamperMap(segment,column))/ ...
        (p.DamperMap(segment+1,1)-p.DamperMap(segment,1));
    magnitude=p.DamperMap(segment,column)+gradient*(speed-p.DamperMap(segment,1));
    force(wheel)=direction*magnitude/ratio(wheel);
    slope(wheel)=gradient/ratio(wheel)^2;
    if abs(damperVelocity(wheel))>p.DamperMap(end,1),slope(wheel)=0;end
end
raw=p.SuspensionMechanics(18:21)-wheelRate.*(p.BodyCornerMap*position)+force+antiRoll*position;
loads=max(p.SuspensionMechanics(24),raw);
active=double(raw>p.SuspensionMechanics(24));
dq=active.*(-wheelRate.*p.BodyCornerMap+antiRoll);
dv=-active.*slope.*p.BodyCornerMap;
end
