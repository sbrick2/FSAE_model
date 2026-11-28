function [speedGrid, powertrainSpeedLimit] = createGGVSpeedGrid(config, requestedSpeedGrid)
%CREATEGGVSPEEDGRID Preserve the motor-speed discontinuity between speed nodes.
%   Full maps include the exact motor-speed boundary and its right-hand
%   limit. Scalar requests remain single layers for parallel map generation.

arguments
    config (1, 1) struct
    requestedSpeedGrid (1, :) double {mustBeNonnegative, mustBeFinite}
end

speedGrid = unique(requestedSpeedGrid);
powertrainSpeedLimit = config.Powertrain.MotorSpeedLimit * ...
    config.Tire.EffectiveRadius / config.Powertrain.GearRatio;
validateattributes(powertrainSpeedLimit, {'double'}, ...
    {'scalar', 'positive', 'finite'});
if numel(speedGrid) < 2
    return
end

% Keep both sides of the hard torque cutoff adjacent, so interpolation
% cannot spread it across a whole uniform speed interval.
rightLimit = powertrainSpeedLimit + max(1.0e-6, ...
    64.0 * eps(powertrainSpeedLimit));
boundary = [powertrainSpeedLimit, rightLimit];
boundary = boundary(boundary >= speedGrid(1) & boundary <= speedGrid(end));
speedGrid = unique([speedGrid, boundary]);
end
