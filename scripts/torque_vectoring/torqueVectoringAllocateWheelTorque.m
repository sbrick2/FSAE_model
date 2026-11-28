function [motorTorqueRequest, frictionBrakeTorqueRequest, ...
    regenTorqueRequest, totalPowerRequest, allocatedYawMoment, ...
    wheelTorqueUnconstrained, controllerSaturated] = ...
    torqueVectoringAllocateWheelTorque(desiredLongitudinalForce, desiredYawMoment, ...
    motorSpeed, enableTV, enableRegen, enableActuation, tireRadius, ...
    gearRatio, gearEfficiency, motorTorqueLimit, motorSpeedLimit, ...
    inverterEfficiency, drivePowerLimit, regenPowerLimit, trackFront, ...
    trackRear, brakeMaxTorque, powerEpsilon)
%TorqueVectoringALLOCATEWHEELTORQUE Allocate TV0/TV1 motor and friction-brake requests.
%   Wheel order is [FL; FR; RL; RR]. Motor torque is motor-shaft torque in
%   N*m. Positive allocated yaw moment is a left-turn moment. The allocator
%   removes common longitudinal torque before sacrificing differential
%   yaw torque when the total motor mechanical-power limit is reached.

motorTorqueRequest = zeros(4, 1);
frictionBrakeTorqueRequest = zeros(4, 1);
regenTorqueRequest = zeros(4, 1);
totalPowerRequest = 0.0;
allocatedYawMoment = 0.0;
wheelTorqueUnconstrained = zeros(4, 1);
controllerSaturated = false;

if ~enableActuation
    return
end

desiredLongitudinalForce = finiteOr(desiredLongitudinalForce, 0.0);
desiredYawMoment = finiteOr(desiredYawMoment, 0.0);
motorSpeed = sanitizeVector(motorSpeed, 0.0);
brakeMaxTorque = sanitizeVector(brakeMaxTorque, 0.0);

safeRadius = max(abs(finiteOr(tireRadius, 0.0)), 1.0e-6);
safeGearProduct = max(abs(finiteOr(gearRatio, 0.0) * ...
    finiteOr(gearEfficiency, 0.0)), 1.0e-6);
torqueLimit = max(abs(finiteOr(motorTorqueLimit, 0.0)), 0.0);
speedLimit = max(abs(finiteOr(motorSpeedLimit, 0.0)), 1.0e-6);
safePowerEpsilon = max(abs(finiteOr(powerEpsilon, 0.0)), 1.0e-6);
torqueEpsilon = 1.0e-9;
effectiveInverterEfficiency = min(1.0, ...
    max(finiteOr(inverterEfficiency, 0.0), 1.0e-6));
safeTrackFront = max(abs(finiteOr(trackFront, 0.0)), 1.0e-6);
safeTrackRear = max(abs(finiteOr(trackRear, 0.0)), 1.0e-6);

commonTorque = desiredLongitudinalForce * safeRadius / ...
    (4.0 * safeGearProduct);
yawTorqueDelta = 0.0;
enableDifferential = logical(enableTV) && ...
    (desiredLongitudinalForce >= 0.0 || logical(enableRegen));
if enableDifferential
    yawTorqueDelta = desiredYawMoment * safeRadius / ...
        (max(safeTrackFront + safeTrackRear, 1.0e-6) * safeGearProduct);
end
rawDifferential = [-yawTorqueDelta; yawTorqueDelta; ...
    -yawTorqueDelta; yawTorqueDelta];
wheelTorqueUnconstrained = commonTorque + rawDifferential;

% Build feasible per-wheel motor torque box BEFORE power limiting so
% ~enableRegen or overspeed inhibition never relies on disallowed negative
% torques to offset positive wheel power.
lowerWheel = -torqueLimit * ones(4, 1);
upperWheel = torqueLimit * ones(4, 1);
for wheelIndex = 1:4
    if ~logical(enableRegen)
        if motorSpeed(wheelIndex) >= 0.0
            lowerWheel(wheelIndex) = 0.0;
        else
            upperWheel(wheelIndex) = 0.0;
        end
    end
    if motorSpeed(wheelIndex) >= speedLimit
        upperWheel(wheelIndex) = min(upperWheel(wheelIndex), 0.0);
    elseif motorSpeed(wheelIndex) <= -speedLimit
        lowerWheel(wheelIndex) = max(lowerWheel(wheelIndex), 0.0);
    end
    lowerWheel(wheelIndex) = min(lowerWheel(wheelIndex), upperWheel(wheelIndex));
end

% Preserve the requested yaw component first, within feasible per-wheel
% motor bounds. Common longitudinal torque consumes only the remaining
% per-wheel margin.
differentialScale = 1.0;
for wheelIndex = 1:4
    if rawDifferential(wheelIndex) > torqueEpsilon
        differentialScale = min(differentialScale, ...
            max(0.0, upperWheel(wheelIndex)) / rawDifferential(wheelIndex));
    elseif rawDifferential(wheelIndex) < -torqueEpsilon
        differentialScale = min(differentialScale, ...
            max(0.0, -lowerWheel(wheelIndex)) / (-rawDifferential(wheelIndex)));
    end
end
differentialTorque = min(upperWheel, max(lowerWheel, ...
    differentialScale * rawDifferential));
if abs(commonTorque) <= torqueEpsilon
    commonScaleMotor = 0.0;
elseif commonTorque > 0.0
    commonScaleMotor = min((upperWheel - differentialTorque) / ...
        commonTorque);
else
    commonScaleMotor = min((lowerWheel - differentialTorque) / ...
        commonTorque);
end
commonScaleMotor = min(1.0, max(0.0, commonScaleMotor));

driveElectricalPowerLimit = max(finiteOr(drivePowerLimit, 0.0), 0.0);
regenElectricalPowerLimit = max(finiteOr(regenPowerLimit, 0.0), 0.0);
differentialElecPower = computeBatteryPower(differentialTorque, ...
    motorSpeed, effectiveInverterEfficiency);

% If the yaw component alone violates a battery power limit, scale it down.
if differentialElecPower > driveElectricalPowerLimit + safePowerEpsilon || ...
        differentialElecPower < -regenElectricalPowerLimit - safePowerEpsilon
    loDiff = 0.0;
    hiDiff = 1.0;
    for iter = 1:24
        midDiff = 0.5 * (loDiff + hiDiff);
        pMid = computeBatteryPower(midDiff * differentialTorque, ...
            motorSpeed, effectiveInverterEfficiency);
        if pMid <= driveElectricalPowerLimit + safePowerEpsilon && ...
                pMid >= -regenElectricalPowerLimit - safePowerEpsilon
            loDiff = midDiff;
        else
            hiDiff = midDiff;
        end
    end
    differentialTorque = loDiff * differentialTorque;
    controllerSaturated = true;
    if abs(commonTorque) <= torqueEpsilon
        commonScaleMotor = 0.0;
    elseif commonTorque > 0.0
        commonScaleMotor = min((upperWheel - differentialTorque) / commonTorque);
    else
        commonScaleMotor = min((lowerWheel - differentialTorque) / commonTorque);
    end
    commonScaleMotor = min(1.0, max(0.0, commonScaleMotor));
end

commonScalePower = commonScaleMotor;
fullMotorTorque = min(upperWheel, max(lowerWheel, ...
    differentialTorque + commonScaleMotor * commonTorque));
fullElecPower = computeBatteryPower(fullMotorTorque, ...
    motorSpeed, effectiveInverterEfficiency);
if fullElecPower > driveElectricalPowerLimit + safePowerEpsilon || ...
        fullElecPower < -regenElectricalPowerLimit - safePowerEpsilon
    loCommon = 0.0;
    hiCommon = commonScaleMotor;
    for iter = 1:24
        midCommon = 0.5 * (loCommon + hiCommon);
        cand = min(upperWheel, max(lowerWheel, ...
            differentialTorque + midCommon * commonTorque));
        pCand = computeBatteryPower(cand, motorSpeed, ...
            effectiveInverterEfficiency);
        if pCand <= driveElectricalPowerLimit + safePowerEpsilon && ...
                pCand >= -regenElectricalPowerLimit - safePowerEpsilon
            loCommon = midCommon;
        else
            hiCommon = midCommon;
        end
    end
    commonScalePower = loCommon;
end
commonScale = min(commonScaleMotor, commonScalePower);
motorTorqueRequest = min(upperWheel, max(lowerWheel, ...
    differentialTorque + commonScale * commonTorque));
for wheelIndex = 1:4
    if (motorSpeed(wheelIndex) >= speedLimit && ...
            motorTorqueRequest(wheelIndex) > 0.0) || ...
            (motorSpeed(wheelIndex) <= -speedLimit && ...
            motorTorqueRequest(wheelIndex) < 0.0)
        motorTorqueRequest(wheelIndex) = 0.0;
        controllerSaturated = true;
    end
end

regenTorqueRequest = max(0.0, -motorTorqueRequest);
totalPowerRequest = computeBatteryPower(motorTorqueRequest, ...
    motorSpeed, effectiveInverterEfficiency);

requestedBrakeForce = max(0.0, -desiredLongitudinalForce);
availableRegenForce = sum(regenTorqueRequest) * safeGearProduct / ...
    safeRadius;
residualBrakeForce = max(0.0, requestedBrakeForce - ...
    availableRegenForce);
totalBrakeTorqueDemand = residualBrakeForce * safeRadius;
brakeCapacity = sum(max(brakeMaxTorque, 0.0));
if brakeCapacity > torqueEpsilon
    brakeScale = min(1.0, totalBrakeTorqueDemand / brakeCapacity);
else
    brakeScale = 0.0;
end
frictionBrakeTorqueRequest = brakeScale * max(brakeMaxTorque, 0.0);

allocatedYawMoment = ( ...
    0.5 * safeTrackFront * ...
    (motorTorqueRequest(2) - motorTorqueRequest(1)) + ...
    0.5 * safeTrackRear * ...
    (motorTorqueRequest(4) - motorTorqueRequest(3))) * ...
    safeGearProduct / safeRadius;

controllerSaturated = controllerSaturated || ...
    differentialScale < 1.0 - 1.0e-9 || ...
    commonScale < 1.0 - 1.0e-9 || ...
    any(abs(motorTorqueRequest - wheelTorqueUnconstrained) > 1.0e-9) || ...
    totalBrakeTorqueDemand > brakeCapacity + 1.0e-9;
end

function batteryPower = computeBatteryPower(motorTorque, motorSpeed, ...
    inverterEfficiency)
mechPower = motorTorque .* motorSpeed;
drivePower = sum(max(mechPower, 0.0));
regenPower = sum(min(mechPower, 0.0));
batteryPower = drivePower / inverterEfficiency + ...
    regenPower * inverterEfficiency;
end

function vector = sanitizeVector(vector, fallback)
vector = reshape(vector, 4, 1);
for index = 1:4
    vector(index) = finiteOr(vector(index), fallback);
end
end

function value = finiteOr(value, fallback)
if ~isfinite(value)
    value = fallback;
end
end
