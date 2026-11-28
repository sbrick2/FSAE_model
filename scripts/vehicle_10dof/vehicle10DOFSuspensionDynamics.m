function [stateDerivative, normalLoad, camberAngle, suspensionDeflection, ...
        damperVelocity, suspensionForce] = vehicle10DOFSuspensionDynamics( ...
        state, ax, ay, downforceFront, downforceRear, roadHeight, ...
        roadVelocity, mechanics, damperMap)
%VEHICLE10DOFSUSPENSIONDYNAMICS Compilable heave, roll, and pitch equations.
%   State order: heave, roll, pitch, heave velocity, roll rate, pitch rate.
%   MECHANICS is packed by vehicle10DOFSuspensionParameters; DAMPERMAP columns
%   are velocity, compression force, and rebound force. Continuous states
%   belong to the enclosing standard Simulink Integrator.
%#codegen

mass = mechanics(1);
gravity = mechanics(2);
inertiaRoll = mechanics(3);
inertiaPitch = mechanics(4);
cgHeight = mechanics(5);
distanceFront = mechanics(6);
distanceRear = mechanics(7) - distanceFront;
trackFront = mechanics(8);
trackRear = mechanics(9);
wheelRate = mechanics(10:13);
motionRatio = mechanics(14:17);
staticNormalLoad = mechanics(18:21);
additionalRollStiffness = mechanics(22:23);
normalLoadFloor = mechanics(24);
xCorner = [distanceFront; distanceFront; -distanceRear; -distanceRear];
yCorner = [trackFront / 2; -trackFront / 2; trackRear / 2; -trackRear / 2];

bodyCornerPosition = state(1) + yCorner .* state(2) - xCorner .* state(3);
bodyCornerVelocity = state(4) + yCorner .* state(5) - xCorner .* state(6);
suspensionDeflection = roadHeight(:) - bodyCornerPosition;
damperVelocity = (roadVelocity(:) - bodyCornerVelocity) ./ motionRatio;
speed = min(abs(damperVelocity), damperMap(end, 1));
compressionMagnitude = interp1(damperMap(:, 1), damperMap(:, 2), speed, "linear");
reboundMagnitude = interp1(damperMap(:, 1), damperMap(:, 3), speed, "linear");
force = zeros(4, 1);
for wheel = 1:4
    if damperVelocity(wheel) >= 0
        force(wheel) = compressionMagnitude(wheel);
    else
        force(wheel) = -reboundMagnitude(wheel);
    end
end
springForce = wheelRate .* suspensionDeflection;
damperForce = force ./ motionRatio;
frontRollForce = additionalRollStiffness(1) * state(2) / trackFront;
rearRollForce = additionalRollStiffness(2) * state(2) / trackRear;
antiRollBarForce = [-frontRollForce; frontRollForce; -rearRollForce; rearRollForce];
suspensionForce = springForce + damperForce + antiRollBarForce;
normalLoad = max(normalLoadFloor, staticNormalLoad + suspensionForce);

verticalAcceleration = (sum(normalLoad) - mass * gravity - ...
    downforceFront - downforceRear) / mass;
rollAcceleration = (dot(yCorner, normalLoad) + mass * ay * cgHeight) / inertiaRoll;
pitchMoment = -dot(xCorner, normalLoad) + distanceFront * downforceFront - ...
    distanceRear * downforceRear - mass * ax * cgHeight;
pitchAcceleration = pitchMoment / inertiaPitch;
stateDerivative = [state(4); state(5); state(6); verticalAcceleration; ...
    rollAcceleration; pitchAcceleration];
% No numerical K&C camber data are supplied for this model.
camberAngle = zeros(4, 1);
end
