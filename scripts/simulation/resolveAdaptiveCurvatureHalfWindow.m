function halfWindow = resolveAdaptiveCurvatureHalfWindow( ...
        speedPreviewStep, requestedHalfWindow, sampleDistance)
%RESOLVEADAPTIVECURVATUREHALFWINDOW Cover each speed-preview interval.
%   Preserve the requested curvature window when it already covers the
%   preview step. Finer track sampling needs more neighboring samples to
%   prevent narrow curvature peaks falling between preview stations.
%   The driver core supports at most 20 samples on each side.

arguments
    speedPreviewStep (1, 1) double {mustBeFinite, mustBePositive}
    requestedHalfWindow (1, 1) double {mustBeFinite, mustBeInteger, ...
        mustBeNonnegative, mustBeLessThanOrEqual(requestedHalfWindow, 20)}
    sampleDistance (1, 1) double {mustBeFinite, mustBePositive}
end

maximumHalfWindow = 20;
maximumCoverage = (2 * maximumHalfWindow + 1) * sampleDistance;
assert(speedPreviewStep <= maximumCoverage, ...
    "FSAE:AAD:CurvaturePreviewGap", ...
    "SpeedPreviewStep (%g m) exceeds the maximum curvature coverage " + ...
    "(%g m) at SampleDistance=%g m. Increase SampleDistance or decrease " + ...
    "SpeedPreviewStep; the driver supports a curvature half-window up to %d.", ...
    speedPreviewStep, maximumCoverage, sampleDistance, maximumHalfWindow);

requiredHalfWindow = ceil(0.5 * (speedPreviewStep / sampleDistance - 1));
halfWindow = max(requestedHalfWindow, requiredHalfWindow);
end
