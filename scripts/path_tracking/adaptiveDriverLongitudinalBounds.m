function [lower, upper, loads] = adaptiveDriverLongitudinalBounds( ...
    speed, accelX, accelY, soc, motorTorque, elapsed, prediction)
%ADAPTIVEDRIVERLONGITUDINALBOUNDS Executable motor and fixed-share brake bounds.
%   ELAPSED=Inf gives settled planning capability. Finite elapsed includes
%   motor slew from the measured torque. The same tire constraint and mixer
%   functions are used by UnifiedControl, including its low-load brake gate.
wheelSpeed = max(speed,0)/prediction.TireRadius * ones(4,1);
[loads,~,capacity] = unifiedControlEstimateWheelConstraints(speed, ...
    wheelSpeed, accelX, accelY, true(4,1), false, false(4,1), ...
    prediction.Mass, prediction.Gravity, prediction.Wheelbase, ...
    prediction.CGHeight, prediction.StaticFront, prediction.RollFront, ...
    prediction.TrackFront, prediction.TrackRear, prediction.TireRadius, ...
    prediction.LowSpeedEpsilon, prediction.Friction, ...
    prediction.MinimumNormalLoad, 0.12, 0.08, 0.25);
motorSpeed = wheelSpeed * prediction.GearRatio;
if isfinite(elapsed)
    torqueStep = prediction.TorqueRate * max(elapsed, 0);
elseif prediction.TorqueRate > 0
    torqueStep = Inf;
else
    torqueStep = 0;
end
lo = max(-prediction.MotorTorqueLimit, motorTorque-torqueStep);
hi = min(prediction.MotorTorqueLimit, motorTorque+torqueStep);
hi(motorSpeed >= prediction.MotorSpeedLimit) = 0;
regen = isfinite(soc) && soc < prediction.SOCUpperLimit;
if ~regen
    lo = max(lo,0);
end
lo = min(lo,hi);
driveForce = min(capacity, max(hi,0)*prediction.GearProduct/prediction.TireRadius);
gearEfficiency = min(max(prediction.GearProduct / max(prediction.GearRatio, 1e-6), 1e-6), 1.0);
drivePower = sum(driveForce.*max(speed,0))/(gearEfficiency*prediction.InverterEfficiency);
if drivePower > prediction.DrivePowerLimit
    driveForce = driveForce * prediction.DrivePowerLimit/max(drivePower,1);
end
[~,~,~,~,~,~,driveActual] = unifiedControlMixActuators(driveForce, ...
    motorSpeed, lo, hi, capacity, regen, prediction.RegenPowerLimit, ...
    prediction.BrakeMaxTorque, prediction.TireRadius, ...
    prediction.GearProduct, prediction.InverterEfficiency, prediction.PowerEpsilon);
[~,~,~,~,~,~,brakeActual] = unifiedControlMixActuators(-capacity, ...
    motorSpeed, lo, hi, capacity, regen, prediction.RegenPowerLimit, ...
    prediction.BrakeMaxTorque, prediction.TireRadius, ...
    prediction.GearProduct, prediction.InverterEfficiency, prediction.PowerEpsilon);
upper = max(0,sum(driveActual)/prediction.Mass);
lower = min(0,sum(brakeActual)/prediction.Mass);
end
