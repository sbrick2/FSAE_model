function metric = calculateBrakingTestMetric(result, scenario)
%CALCULATEBRAKINGTESTMETRIC Measure actual full-brake onset to standstill.
%   Time in seconds, distance in metres, speed in m/s. Initial rest, an
%   unreachable trigger, transient zero crossings and reversing do not pass.
b = scenario.Braking;
metric = struct('Name',"100 km/h to standstill braking time", ...
    'Time',NaN,'Distance',NaN,'RightTimedLap',NaN,'LeftTimedLap',NaN, ...
    'IsValid',false,'FailureReason',"Full braking was not triggered.", ...
    'Metadata',struct('PenaltySeconds',0,'IsPerformanceClaim',false, ...
    'Source',"full hydraulic brake request and actual vehicle speed", ...
    'TargetSpeedKph',b.TargetSpeedKph,'StandstillSpeed',b.StandstillSpeed, ...
    'StandstillHoldTime',b.StandstillHoldTime,'BrakeStartTime',NaN, ...
    'BrakeStartSpeed',NaN,'StopTime',NaN,'ConfirmationTime',NaN, ...
    'AccelerationTime',NaN,'TotalTestTime',NaN, ...
    'BrakeStartIndex',NaN,'StopIndex',NaN,'ConfirmationIndex',NaN));
if ~isfield(result,'Driver') || ...
        ~isfield(result.Driver,'HydraulicBrakeFractionRequest') || ...
        ~isfield(result,'Vehicle') || ~isfield(result.Vehicle,'Speed') || ...
        ~isfield(result,'Time') || ~isfield(result,'Distance')
    return
end
t = double(result.Time(:)); v = double(result.Vehicle.Speed(:));
d = double(result.Distance(:)); brake = double(result.Driver.HydraulicBrakeFractionRequest(:));
if numel(t)<2 || any([numel(v),numel(d),numel(brake)] ~= numel(t)) || ...
        any(~isfinite([t;v;d;brake])) || any(diff(t)<=0)
    metric.FailureReason = "Braking time-series data is missing or invalid.";
    return
end
start = find(brake >= 1-1e-9,1);
if isempty(start), return; end
if max(v(1:start)) < b.TargetSpeed-0.01
    metric.FailureReason = "The vehicle did not reach the braking trigger speed.";
    return
end
metric.Metadata.BrakeStartTime = t(start);
metric.Metadata.BrakeStartSpeed = v(start);
metric.Metadata.BrakeStartIndex = start;
metric.Metadata.AccelerationTime = t(start)-t(1);
metric.FailureReason = "The vehicle did not hold standstill after full braking.";
% Search contiguous low-speed runs; a brief crossing through zero cannot pass.
low = abs(v) <= b.StandstillSpeed & (1:numel(t))' >= start;
edges = diff([false;low;false]);
starts = find(edges==1); ends = find(edges==-1)-1;
run = find(t(ends)-t(starts) >= b.StandstillHoldTime-1e-9,1);
if isempty(run), return; end
stopIndex = starts(run);
confirmed = find(t >= t(stopIndex)+b.StandstillHoldTime-1e-9,1);
metric.Time = t(stopIndex)-t(start);
metric.Distance = d(stopIndex)-d(start);
metric.IsValid = metric.Time>0 && metric.Distance>0;
if ~metric.IsValid, return; end
metric.FailureReason = "";
metric.Metadata.StopTime = t(stopIndex);
metric.Metadata.ConfirmationTime = t(confirmed);
metric.Metadata.StopIndex = stopIndex;
metric.Metadata.ConfirmationIndex = confirmed;
metric.Metadata.TotalTestTime = t(confirmed)-t(1);
end
