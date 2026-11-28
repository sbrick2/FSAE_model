function speed = fsaeWheelLongitudinalSpeed(ux, uy, yawRate, angles, ...
    frontDistance, wheelbase, trackFront, trackRear)
%FSAEWHEELLONGITUDINALSPEED Rigid-body contact velocity in each wheel frame.
%   Uses sensed body motion and steering geometry, not plant tire truth.
%#codegen
x = [frontDistance; frontDistance; frontDistance-wheelbase; frontDistance-wheelbase];
y = [trackFront/2; -trackFront/2; trackRear/2; -trackRear/2];
speed = cos(angles) .* (ux - yawRate .* y) + ...
    sin(angles) .* (uy + yawRate .* x);
end
