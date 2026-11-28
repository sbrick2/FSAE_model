function prediction = createAdaptiveDriverPredictionConfig(parameters, environment)
%CREATEADAPTIVEDRIVERPREDICTIONCONFIG Shared physical prediction parameters.
%   Parameters come from the same dictionary and MF62 profile as the plant
%   and UnifiedControl. No plant force or wheel-load truth is required.
prediction = struct();
prediction.Mass = value(parameters.Vehicle.Mass);
prediction.Gravity = double(environment.Gravity);
prediction.Wheelbase = value(parameters.Vehicle.Wheelbase);
prediction.FrontDistance = value(parameters.Vehicle.CGToFrontAxle);
prediction.RearDistance = prediction.Wheelbase - prediction.FrontDistance;
prediction.YawInertia = value(parameters.Vehicle.InertiaYaw);
prediction.CGHeight = value(parameters.Vehicle.CGHeight);
prediction.StaticFront = value(parameters.Vehicle.StaticLoadDistributionFront);
prediction.RollFront = value(parameters.Vehicle.RollStiffnessDistributionFront);
prediction.TrackFront = value(parameters.Vehicle.TrackFront);
prediction.TrackRear = value(parameters.Vehicle.TrackRear);
prediction.TireRadius = value(parameters.Tire.EffectiveRadius);
prediction.LowSpeedEpsilon = value(parameters.Tire.LowSpeedEpsilon);
prediction.GearProduct = value(parameters.Powertrain.GearRatio) * ...
    value(parameters.Powertrain.GearEfficiency);
prediction.GearRatio = value(parameters.Powertrain.GearRatio);
prediction.MotorTorqueLimit = value(parameters.Powertrain.MotorTorqueLimit);
prediction.MotorSpeedLimit = value(parameters.Powertrain.MotorSpeedLimit);
prediction.MotorResponseTime = value(parameters.Powertrain.MotorResponseTime);
prediction.TorqueRate = prediction.MotorTorqueLimit / ...
    max(prediction.MotorResponseTime, 0.005);
prediction.InverterEfficiency = value(parameters.Powertrain.InverterEfficiency);
prediction.DrivePowerLimit = value(parameters.Battery.PowerLimitDrive);
prediction.RegenPowerLimit = value(parameters.Battery.PowerLimitRegen);
prediction.SOCUpperLimit = value(parameters.Battery.SOCUpperLimit);
prediction.InitialSOC = value(parameters.Battery.InitialSOC);
prediction.PowerEpsilon = value(parameters.Battery.PowerEpsilon);
prediction.BrakeMaxTorque = reshape(value(parameters.Brake.MaxTorquePerWheel),4,1);
prediction.MinimumNormalLoad = 50.0;
loads = prediction.Mass * prediction.Gravity / 2 * ...
    [prediction.StaticFront; prediction.StaticFront; ...
    1-prediction.StaticFront; 1-prediction.StaticFront];
profile = getEffectiveTireProfile(parameters);
prediction.Friction = estimateMF62ControlFriction(loads, ...
    environment.RoadGripScale, environment.RoadMuLimit, profile);
alpha = 1e-4;
[~, positive] = evaluateTireMF62(zeros(1,4), alpha*ones(1,4), ...
    zeros(1,4), loads.', environment.RoadGripScale.', ...
    environment.RoadMuLimit.', profile);
[~, negative] = evaluateTireMF62(zeros(1,4), -alpha*ones(1,4), ...
    zeros(1,4), loads.', environment.RoadGripScale.', ...
    environment.RoadMuLimit.', profile);
stiffness = -(positive-negative)/(2*alpha);
prediction.FrontStiffness = sum(stiffness(1:2));
prediction.RearStiffness = sum(stiffness(3:4));
% The MIL sensor is direct truth emulation; reserve one driver update plus
% the configured motor response. Deployment sensor latency belongs here.
prediction.ResponseTime = 0.01 + prediction.MotorResponseTime;
prediction.HorizonStep = 0.06;
prediction.SolverIterations = 40;
prediction.StateWeights = [100; 120; 2; 12; 8];
prediction.ControlWeights = [0.6; 0.08];
prediction.SteeringIncrementWeight = 8;
prediction.BoundaryWeight = 1000;
prediction.LateralLimitWeight = 40;
assert(all(isfinite([prediction.Mass, prediction.YawInertia, ...
    prediction.FrontStiffness, prediction.RearStiffness])) && ...
    min([prediction.Mass, prediction.YawInertia, ...
    prediction.FrontStiffness, prediction.RearStiffness]) > 0, ...
    'FSAE:AAD:PredictionParameters', 'Prediction requires valid vehicle and tire data.');
end

function numeric = value(record)
if isa(record,'Simulink.Parameter') || (isstruct(record) && isfield(record,'Value'))
    numeric = double(record.Value);
else
    numeric = double(record);
end
end
