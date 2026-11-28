function p = createMechanicalDriverPredictionConfig(parameters, environment)
%CREATEMECHANICALDRIVERPREDICTIONCONFIG Freeze plant data for nonlinear driving.
% Numeric only: no parameter records or profile metadata enter generated code.
p = createAdaptiveDriverPredictionConfig(parameters, environment);
profile = getEffectiveTireProfile(parameters);
p.TireProfile = struct('Reference',profile.Reference, ...
    'InputPressurePa',profile.InputPressurePa, 'UseRuntimePressure',false, ...
    'Longitudinal',profile.Longitudinal,'Lateral',profile.Lateral, ...
    'Combined',profile.Combined);
p.RoadGrip = reshape(double(environment.RoadGripScale),4,1);
p.RoadMu = reshape(double(environment.RoadMuLimit),4,1);
p.AirDensity = double(environment.AirDensity);
p.WindGlobal = reshape(double(environment.WindVelocityGlobal),3,1);
p.DragArea = number(parameters.Aero.CdA);
p.AeroSpeedEpsilon = number(parameters.Aero.SpeedEpsilon);
p.DownforceArea = number(parameters.Aero.ClAFront)+number(parameters.Aero.ClARear);
p.DownforceFront = number(parameters.Aero.DownforceBalanceFront);
p.AeroYawGrid = deg2rad(number(parameters.Aero.YawAngleGrid(:)));
p.AeroYawScale = number(parameters.Aero.YawDownforceScale);
p.BatteryEnergy = number(parameters.Battery.Capacity);
p.WheelInertia = number(parameters.Tire.WheelInertia);
p.WheelIntegrationStep = 0.004;
p.EnableTC = true;
p.EnableRegen = true;
p.AckermannRate = number(parameters.Vehicle.AckermannRate);
if ~isfinite(p.AckermannRate), p.AckermannRate = 1; end
p.KinematicsTable = suspensionKinematicsParameters(parameters.Vehicle);
p.SteeringTable = suspensionAckermannParameters(parameters.Vehicle);
assert(isfield(parameters,'Vehicle10DOFSuspension'), ...
    'FSAE:MechanicalDriver:SuspensionData', ...
    'The nonlinear driver requires the installed suspension runtime data.');
s = parameters.Vehicle10DOFSuspension;
p.SuspensionMechanics = vehicle10DOFSuspensionParameters(s);
p.DamperMap = [s.DamperVelocityBreakpoints(:), ...
    s.DamperCompressionForce(:),s.DamperReboundForce(:)];
p.CornerX = [p.FrontDistance;p.FrontDistance;-p.RearDistance;-p.RearDistance];
p.CornerY = [p.TrackFront;-p.TrackFront;p.TrackRear;-p.TrackRear]/2;
p.BodyCornerMap = [ones(4,1),p.CornerY,-p.CornerX];
p.BodyMass = diag([p.Mass,s.InertiaRoll,s.InertiaPitch]);
p.BodyStiffness = p.BodyCornerMap.'*diag(s.WheelRate)*p.BodyCornerMap;
p.BodyStiffness(2,2) = p.BodyStiffness(2,2)+sum(s.AdditionalRollStiffness);
p.MaximumSlip = 0.12;
p.AllocatorIterations = 12;
p.ForceWeight = 4;
p.YawWeight = 4;
p.Regularization = 1e-4;
p.IntegrationStep = 0.015;
p.HorizonStep = 0.08;
p.SQPMaxIterations = 3;
p.QPMaxIterations = 100;
p.ProgressWeight = 10;
p.PathWeight = 3;
p.HeadingWeight = 8;
p.SpeedWeight = 0.4;
p.SideslipWeight = 0.5;
p.ControlRateWeights = [4;0.15;0.3];
p.ControlScale = [0.5;p.Mass*10;p.Mass*4];
p.StateScale = [1;0.2;5;2;20;20;0.05;0.1;0.1;1;1;1; ...
    p.MotorTorqueLimit*ones(4,1);1;0.5;p.MotorTorqueLimit*ones(4,1)];
p.ConstraintTolerance = 0.015;
p.ForceResidualTolerance = 0.03;
p.MaximumSteeringRate = 6;
p.MaximumSteeringAngle = 0.5;
if p.SteeringTable(1,5)>0.5
    p.MaximumSteeringAngle=min(p.MaximumSteeringAngle, ...
        min(-p.SteeringTable(1,1),p.SteeringTable(end,1)));
end
p.FrontHalfEnvelope = (p.TrackFront+0.1905)/2;
p.RearHalfEnvelope = (p.TrackRear+0.1905)/2;
p.BoundaryReserve = 0.5;
p.OptimizationSampleTime = 0.05;
assert(all(isfinite([p.DragArea,p.DownforceArea,p.BatteryEnergy])) && ...
    p.BatteryEnergy>0,'FSAE:MechanicalDriver:Parameters','Invalid physical data.');
end

function x = number(record)
if isa(record,'Simulink.Parameter') || (isstruct(record) && isfield(record,'Value'))
    x = double(record.Value);
else
    x = double(record);
end
end
