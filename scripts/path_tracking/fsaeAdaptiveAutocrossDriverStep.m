function [command, nextState, debug] = ...
    fsaeAdaptiveAutocrossDriverStep(trackData, sensor, state, config, powertrain)
%FSAEADAPTIVEAUTOCROSSDRIVERSTEP Reachable trajectory and joint predictive driver.
%   Geometry, speed, yaw and sideslip share one physical station coordinate.
%   Powertrain state supplies SOC and measured motor torque to the capability
%   predictor. The four-input API uses configured initial SOC for offline tests.

if nargin < 5
    powertrain = struct('BatterySOC',config.Prediction.InitialSOC, ...
        'MotorTorqueActual',zeros(4,1));
end
command = zeroCommand();
nextState = state;
debug = zeroDebug();

sampleCount = min(double(trackData.SampleCount), ...
    double(numel(trackData.X)));
poseIsFinite = isfinite(sensor.PositionX) && ...
    isfinite(sensor.PositionY) && isfinite(sensor.Heading) && ...
    isfinite(sensor.LongitudinalSpeed);
trackIsUsable = sampleCount >= 2 && ...
    isfinite(trackData.SampleDistance) && trackData.SampleDistance > 0 && ...
    isfinite(trackData.X(1)) && isfinite(trackData.Y(1));
if ~trackIsUsable || ~sensor.PoseValid || ~poseIsFinite
    command = failSafeCommand(config);
    nextState.PreviousIndex = 1.0;
    nextState.PreviousReferenceIndex = 1.0;
    nextState.PreviousSteering = 0.0;
    nextState.SpeedIntegrator = 0.0;
    nextState.PredictiveControls = zeros(2,16);
    return
end

isClosed = logical(trackData.IsClosed);
physicalPreviousIndex = floor(double(state.PreviousIndex));
if physicalPreviousIndex < 1 || physicalPreviousIndex > sampleCount
    physicalPreviousIndex = 1;
end
[physicalIndex, physicalFraction, physicalProjectedX, ...
    physicalProjectedY] = projectVehicle( ...
    trackData.X, trackData.Y, sensor.PositionX, sensor.PositionY, ...
    physicalPreviousIndex, sampleCount, isClosed, ...
    config.ProjectionSearchWindow);
nextState.PreviousIndex = physicalIndex;
physicalNextIndex = adjacentIndex(physicalIndex + 1, ...
    sampleCount, isClosed);
physicalHeading = interpolateAngle(trackData.Heading(physicalIndex), ...
    trackData.Heading(physicalNextIndex), physicalFraction);
physicalCurvature = interpolateLinear( ...
    trackData.Curvature(physicalIndex), ...
    trackData.Curvature(physicalNextIndex), physicalFraction);

[boundaryMargin, ~] = ...
    projectVehicleEnvelopeClearance(trackData, sensor, ...
    physicalIndex, sampleCount, isClosed, config);

referencePathValid = logical(trackData.ReferencePathValid) && ...
    isfinite(trackData.ReferenceSampleDistance) && ...
    trackData.ReferenceSampleDistance > 0.0;
if referencePathValid
    referenceIndex = physicalIndex;
    referenceFraction = physicalFraction;
    referenceNextIndex = adjacentIndex(referenceIndex + 1, ...
        sampleCount, isClosed);
    referenceProjectedX = interpolateLinear( ...
        trackData.ReferenceX(referenceIndex), ...
        trackData.ReferenceX(referenceNextIndex), referenceFraction);
    referenceProjectedY = interpolateLinear( ...
        trackData.ReferenceY(referenceIndex), ...
        trackData.ReferenceY(referenceNextIndex), referenceFraction);
    % Reference arrays share the physical station index; preview distances
    % therefore use the physical station spacing even when the offset path
    % has a slightly different geometric length.
    referenceSampleDistance = double(trackData.SampleDistance);
else
    referenceIndex = physicalIndex;
    referenceFraction = physicalFraction;
    referenceProjectedX = physicalProjectedX;
    referenceProjectedY = physicalProjectedY;
    referenceSampleDistance = double(trackData.SampleDistance);
end
nextState.PreviousReferenceIndex = referenceIndex;
referenceNextIndex = adjacentIndex(referenceIndex + 1, ...
    sampleCount, isClosed);
referenceHeading = interpolateAngle( ...
    trackData.ReferenceHeading(referenceIndex), ...
    trackData.ReferenceHeading(referenceNextIndex), referenceFraction);

referenceBlend = referencePathBlend(referencePathValid, ...
    boundaryMargin, physicalCurvature, config);
[previewBoundaryMargin, ~] = ...
    previewReferenceEnvelopeClearance(trackData, referenceIndex, ...
    referenceFraction, referenceSampleDistance, sampleCount, ...
    isClosed, config);
previewBoundaryMargin = interpolateLinear(boundaryMargin, ...
    previewBoundaryMargin, referenceBlend);
controlBoundaryMargin = min(boundaryMargin, previewBoundaryMargin);
referenceBlend = referencePathBlend(referencePathValid, ...
    controlBoundaryMargin, physicalCurvature, config);
projectedX = interpolateLinear(physicalProjectedX, ...
    referenceProjectedX, referenceBlend);
projectedY = interpolateLinear(physicalProjectedY, ...
    referenceProjectedY, referenceBlend);
currentHeading = interpolateAngle(physicalHeading, ...
    referenceHeading, referenceBlend);
deltaX = sensor.PositionX - projectedX;
deltaY = sensor.PositionY - projectedY;
lateralError = -deltaX * sin(currentHeading) + ...
    deltaY * cos(currentHeading);
speedMagnitude = max(0.0, double(sensor.LongitudinalSpeed));
if ~isfinite(powertrain.BatterySOC)
    powertrain.BatterySOC = config.Prediction.InitialSOC;
end
trajectory = adaptiveDriverLocalTrajectory(trackData, physicalIndex, ...
    physicalFraction, referenceBlend, speedMagnitude, powertrain, config);
headingError = wrapAngle(sensor.Heading-currentHeading);
lateralSpeed = 0.0;
yawRate = speedMagnitude*physicalCurvature;
if sensor.IMUValid
    if isfinite(sensor.LateralSpeed)
        lateralSpeed = double(sensor.LateralSpeed);
    end
    if isfinite(sensor.YawRate)
        yawRate = double(sensor.YawRate);
    end
end
initial = [lateralError;headingError;lateralSpeed;yawRate;speedMagnitude];
warmControls = zeros(2,16);
if isfield(state,'PredictiveControls')
    warmControls = state.PredictiveControls;
end
[steering,acceleration,controls] = adaptiveDriverPredictiveControl( ...
    initial,state.PreviousSteering,warmControls,trajectory,powertrain,config);
command.SteeringRackAngleRequest = steering;
command.SteeringWheelAngleRequest = config.SteeringWheelRatio*steering;
command.LongitudinalAccelerationRequest = acceleration;
command.BrakePressureRequest = max(0,-acceleration)*config.BrakePressurePerAcceleration;
command.EnableTV = logical(config.EnableTV);
command.EnableTC = logical(config.EnableTC);
command.EnableRegen = logical(config.EnableRegen);
command.DriverMode = uint8(2);
nextState.PreviousSteering = steering;
nextState.SpeedIntegrator = 0.0;
shift = min(1,config.ControlSampleTime/config.Prediction.HorizonStep);
nextState.PredictiveControls = controls;
nextState.PredictiveControls(:,1:15) = controls(:,1:15)+ ...
    shift*(controls(:,2:16)-controls(:,1:15));
debug.SafeSpeed = trajectory.Speed(1);
debug.LateralError = lateralError;
% Keep the debug bus convention: path-minus-vehicle heading.
debug.HeadingError = -headingError;
debug.BoundaryMargin = boundaryMargin;
debug.TargetCurvature = trajectory.Curvature(1);
debug.LimitingCurvature = trajectory.Curvature(1);
debug.LateralUtilization = min(1,abs(speedMagnitude*yawRate)/ ...
    max(config.LateralAccelerationLimit,1e-6));
debug.ProjectedX = projectedX;
debug.ProjectedY = projectedY;
[minimumSpeed,limitingIndex] = min(trajectory.Speed);
debug.PreviewBrakingDistance = (limitingIndex-1)*trajectory.Spacing;
debug.PreviewBrakingTargetSpeed = minimumSpeed;
debug.PreviewBrakingDeceleration = max(0,-trajectory.Acceleration(1));
debug.PreviewBrakingActive = trajectory.Acceleration(1)<-1e-3;
end

function blend = referencePathBlend(referencePathValid, ...
        boundaryMargin, physicalCurvature, config)
if ~referencePathValid
    blend = 0.0;
    return
end
marginCoordinate = (boundaryMargin - ...
    config.EmergencyBoundaryMargin) / max(config.BoundaryReserve - ...
    config.EmergencyBoundaryMargin, 1.0e-6);
marginWeight = smoothStep01(marginCoordinate);
curvatureCoordinate = (abs(physicalCurvature) - ...
    config.ReferencePathCurvatureBlendStart) / ...
    max(config.ReferencePathCurvatureBlendEnd - ...
    config.ReferencePathCurvatureBlendStart, 1.0e-6);
curvatureWeight = 1.0 - smoothStep01(curvatureCoordinate);
blend = min(1.0, max(0.0, config.ReferencePathMaximumBlend)) * ...
    marginWeight * curvatureWeight;
end

function [clearance, correctionSign] = ...
        previewReferenceEnvelopeClearance(trackData, referenceIndex, ...
        referenceFraction, referenceSampleDistance, sampleCount, ...
        isClosed, config)
previewDistance = max(0.0, double(config.BoundaryPreviewDistance));
[referenceTargetIndex, referenceTargetFraction] = offsetCoordinate( ...
    referenceIndex, referenceFraction, previewDistance, ...
    referenceSampleDistance, sampleCount, isClosed);
referenceNextIndex = adjacentIndex(referenceTargetIndex + 1, ...
    sampleCount, isClosed);
clearance = interpolateLinear( ...
    trackData.ReferenceEnvelopeClearance(referenceTargetIndex), ...
    trackData.ReferenceEnvelopeClearance(referenceNextIndex), ...
    referenceTargetFraction);
direction = interpolateLinear( ...
    trackData.ReferenceBoundaryCorrectionSign(referenceTargetIndex), ...
    trackData.ReferenceBoundaryCorrectionSign(referenceNextIndex), ...
    referenceTargetFraction);
correctionSign = 0.0;
if direction < -0.5
    correctionSign = -1.0;
elseif direction > 0.5
    correctionSign = 1.0;
end
end

function [clearance, correctionSign] = ...
        projectVehicleEnvelopeClearance(trackData, sensor, ...
        baseIndex, sampleCount, isClosed, config)
[clearance, correctionSign] = projectPoseEnvelopeClearance( ...
    trackData, sensor.PositionX, sensor.PositionY, sensor.Heading, ...
    baseIndex, sampleCount, isClosed, config);
end

function [clearance, correctionSign] = ...
        projectPoseEnvelopeClearance(trackData, positionX, positionY, ...
        heading, baseIndex, sampleCount, isClosed, config)
% Project all four nominal tire outer-edge points onto actual track segments.
localPoints = [ ...
    config.CGToFrontAxle, config.FrontHalfEnvelope; ...
    config.CGToFrontAxle, -config.FrontHalfEnvelope; ...
    -config.CGToRearAxle, config.RearHalfEnvelope; ...
    -config.CGToRearAxle, -config.RearHalfEnvelope];
cosineHeading = cos(heading);
sineHeading = sin(heading);
minimumLeftClearance = realmax;
minimumRightClearance = realmax;
for pointIndex = 1:4
    localX = localPoints(pointIndex, 1);
    localY = localPoints(pointIndex, 2);
    pointX = positionX + localX * cosineHeading - ...
        localY * sineHeading;
    pointY = positionY + localX * sineHeading + ...
        localY * cosineHeading;
    [pointIndexOnTrack, pointFraction, projectedX, projectedY] = ...
        projectVehicle(trackData.X, trackData.Y, pointX, pointY, ...
        baseIndex, sampleCount, isClosed, ...
        config.ProjectionSearchWindow);
    pointNextIndex = adjacentIndex(pointIndexOnTrack + 1, ...
        sampleCount, isClosed);
    pointHeading = interpolateAngle( ...
        trackData.Heading(pointIndexOnTrack), ...
        trackData.Heading(pointNextIndex), pointFraction);
    pointLateralError = -(pointX - projectedX) * sin(pointHeading) + ...
        (pointY - projectedY) * cos(pointHeading);
    pointLeftWidth = interpolateLinear( ...
        trackData.LeftHalfWidth(pointIndexOnTrack), ...
        trackData.LeftHalfWidth(pointNextIndex), pointFraction);
    pointRightWidth = interpolateLinear( ...
        trackData.RightHalfWidth(pointIndexOnTrack), ...
        trackData.RightHalfWidth(pointNextIndex), pointFraction);
    if pointLateralError >= 0.0
        pointClearance = pointLeftWidth - pointLateralError;
        minimumLeftClearance = min(minimumLeftClearance, pointClearance);
    else
        pointClearance = pointRightWidth + pointLateralError;
        minimumRightClearance = min(minimumRightClearance, pointClearance);
    end
end
clearance = min(minimumLeftClearance, minimumRightClearance);
sideTolerance = 1.0e-9;
if minimumLeftClearance < minimumRightClearance - sideTolerance
    correctionSign = -1.0;
elseif minimumRightClearance < minimumLeftClearance - sideTolerance
    correctionSign = 1.0;
else
    correctionSign = 0.0;
end
end

function [bestIndex, bestFraction, projectedX, projectedY] = ...
    projectVehicle(pathX, pathY, vehicleX, vehicleY, previousIndex, ...
    sampleCount, isClosed, searchWindow)
window = min(floor(double(searchWindow)), floor(sampleCount / 2));
bestIndex = previousIndex;
bestFraction = 0.0;
projectedX = pathX(previousIndex);
projectedY = pathY(previousIndex);
bestDistanceSquared = realmax;
for offset = -window:window
    candidate = adjacentIndex(previousIndex + offset, ...
        sampleCount, isClosed);
    if ~isClosed && candidate >= sampleCount
        candidate = sampleCount - 1;
    end
    nextCandidate = adjacentIndex(candidate + 1, sampleCount, isClosed);
    segmentX = pathX(nextCandidate) - pathX(candidate);
    segmentY = pathY(nextCandidate) - pathY(candidate);
    segmentLengthSquared = segmentX^2 + segmentY^2;
    if segmentLengthSquared > eps
        fraction = ((vehicleX - pathX(candidate)) * segmentX + ...
            (vehicleY - pathY(candidate)) * segmentY) / ...
            segmentLengthSquared;
        fraction = min(1.0, max(0.0, fraction));
    else
        fraction = 0.0;
    end
    candidateX = pathX(candidate) + fraction * segmentX;
    candidateY = pathY(candidate) + fraction * segmentY;
    distanceSquared = (candidateX - vehicleX)^2 + ...
        (candidateY - vehicleY)^2;
    if distanceSquared < bestDistanceSquared
        bestDistanceSquared = distanceSquared;
        bestIndex = candidate;
        bestFraction = fraction;
        projectedX = candidateX;
        projectedY = candidateY;
    end
end
end

function [index, fraction] = offsetCoordinate(baseIndex, baseFraction, ...
    distanceAhead, sampleDistance, sampleCount, isClosed)
protectedSpacing = max(double(sampleDistance), 1.0e-6);
coordinate = double(baseIndex - 1) + baseFraction + ...
    distanceAhead / protectedSpacing;
if isClosed
    coordinate = mod(coordinate, sampleCount);
    baseCoordinate = floor(coordinate);
    index = baseCoordinate + 1;
    fraction = coordinate - baseCoordinate;
else
    coordinate = min(double(sampleCount - 1), max(0.0, coordinate));
    if coordinate >= sampleCount - 1
        index = sampleCount;
        fraction = 0.0;
    else
        baseCoordinate = floor(coordinate);
        index = baseCoordinate + 1;
        fraction = coordinate - baseCoordinate;
    end
end
end

function index = adjacentIndex(rawIndex, sampleCount, isClosed)
if isClosed
    index = mod(rawIndex - 1, sampleCount) + 1;
else
    index = min(sampleCount, max(1, rawIndex));
end
index = floor(index);
end

function output = interpolateLinear(first, second, fraction)
output = first + fraction * (second - first);
end

function output = interpolateAngle(first, second, fraction)
difference = wrapAngle(second - first);
output = wrapAngle(first + fraction * difference);
end

function output = smoothStep01(input)
coordinate = min(1.0, max(0.0, input));
output = coordinate^2 * (3.0 - 2.0 * coordinate);
end

function output = wrapAngle(input)
output = atan2(sin(input), cos(input));
end

function command = zeroCommand()
command = struct( ...
    "SteeringWheelAngleRequest", 0.0, ...
    "SteeringRackAngleRequest", 0.0, ...
    "LongitudinalAccelerationRequest", 0.0, ...
    "DriveTorqueRequest", 0.0, ...
    "BrakePressureRequest", 0.0, ...
    "EnableTV", false, ...
    "EnableTC", false, ...
    "EnableRegen", true, ...
    "EnableEnergyManagement", false, ...
    "DriverMode", uint8(0));
end

function command = failSafeCommand(config)
command = zeroCommand();
command.LongitudinalAccelerationRequest = ...
    -max(0.0, config.MaximumDeceleration);
command.BrakePressureRequest = ...
    max(0.0, config.MaximumDeceleration) * ...
    config.BrakePressurePerAcceleration;
command.EnableTC = logical(config.EnableTC);
command.EnableRegen = logical(config.EnableRegen);
command.DriverMode = uint8(2);
end

function debug = zeroDebug()
debug = struct( ...
    "SafeSpeed", 0.0, ...
    "LateralError", 0.0, ...
    "HeadingError", 0.0, ...
    "BoundaryMargin", 0.0, ...
    "TargetCurvature", 0.0, ...
    "LimitingCurvature", 0.0, ...
    "LateralUtilization", 0.0, ...
    "ProjectedX", 0.0, ...
    "ProjectedY", 0.0, ...
    "PreviewBrakingDeceleration", 0.0, ...
    "PreviewBrakingDistance", 0.0, ...
    "PreviewBrakingTargetSpeed", 0.0, ...
    "PreviewBrakingActive", false);
end
