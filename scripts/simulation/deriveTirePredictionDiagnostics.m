function result = deriveTirePredictionDiagnostics(result)
%DERIVETIREPREDICTIONDIAGNOSTICS Compare recorded forces with steady MF62.
%   Uses the run snapshot only. A transient/steady force difference is a
%   prediction-model diagnostic, not a calibration error or a pass/fail gate.
arguments
    result (1, 1) struct
end
diagnostic = struct("Available", false, "ReferenceModel", "steady_state_mf62", ...
    "TransientMismatchExpected", false, "Reason", "No captured MF62 parameters");
if ~isfield(result, "Meta") || ~isfield(result.Meta, "Replay") || ...
        ~isfield(result.Meta.Replay, "Tire")
    result.Meta.TirePrediction = diagnostic;
    return
end
metadata = result.Meta.Replay.Tire;
if ~isfield(metadata, "Model") || ...
        ~any(string(metadata.Model) == ["mf62", "mf62_relaxation"]) || ...
        ~isfield(metadata, "Parameters") || numel(metadata.Parameters) < 29
    result.Meta.TirePrediction = diagnostic;
    return
end
count = numel(result.Time);
fields = ["SlipRatio", "SlipAngle", "CamberAngle", "NormalLoad"];
for field = fields
    if ~isfield(result.Wheel, field) || ~isequal(size(result.Wheel.(field)), [count, 4])
        diagnostic.Reason = "Missing or incompatible Wheel." + field;
        result.Meta.TirePrediction = diagnostic;
        return
    end
end
if ~isequal(size(result.Tire.FxWheel), [count, 4]) || ...
        ~isequal(size(result.Tire.FyWheel), [count, 4])
    diagnostic.Reason = "Missing or incompatible recorded tire forces";
    result.Meta.TirePrediction = diagnostic;
    return
end
grip = roadHistory(result, metadata, "RoadGripScale", count);
mu = roadHistory(result, metadata, "RoadMuLimit", count);
referenceX = NaN(count, 4);
referenceY = NaN(count, 4);
for index = 1:count
    input = [result.Wheel.SlipRatio(index, :), result.Wheel.SlipAngle(index, :), ...
        result.Wheel.CamberAngle(index, :), result.Wheel.NormalLoad(index, :), ...
        grip(index, :), mu(index, :)].';
    if all(isfinite(input(1:20))) && all(~isnan(input(21:24)))
        force = evaluateTireMF62Codegen(input, metadata.Parameters);
        referenceX(index, :) = force(1:4).';
        referenceY(index, :) = force(5:8).';
    end
end
result.Tire.SteadyStateFxWheel = referenceX;
result.Tire.SteadyStateFyWheel = referenceY;
result.Tire.SteadyStateFxDifference = result.Tire.FxWheel - referenceX;
result.Tire.SteadyStateFyDifference = result.Tire.FyWheel - referenceY;
result.Metrics.TireSteadyStateFxRMSErrorN = timeRMS(result.Time, result.Tire.SteadyStateFxDifference);
result.Metrics.TireSteadyStateFyRMSErrorN = timeRMS(result.Time, result.Tire.SteadyStateFyDifference);
diagnostic.Available = all(isfinite(referenceX), "all") && all(isfinite(referenceY), "all");
diagnostic.TransientMismatchExpected = string(metadata.Model) == "mf62_relaxation";
diagnostic.Reason = "Recorded slip evaluated against captured steady-state MF62";
diagnostic.ValidSampleCount = sum(all(isfinite(referenceX) & isfinite(referenceY), 2));
diagnostic.SampleCount = count;
diagnostic.LongitudinalRelaxationIsMeasured = false;
if isfield(metadata, "Relaxation") && isfield(metadata.Relaxation, "LongitudinalIsMeasured")
    diagnostic.LongitudinalRelaxationIsMeasured = metadata.Relaxation.LongitudinalIsMeasured;
end
result.Meta.TirePrediction = diagnostic;
end

function values = roadHistory(result, metadata, name, count)
values = NaN(count, 4);
source = [];
if isfield(metadata, name)
    source = metadata.(name);
end
if isfield(result, "Environment") && isfield(result.Environment, name) && ...
        ~isempty(result.Environment.(name))
    source = result.Environment.(name);
end
if isscalar(source)
    values(:) = source;
elseif isequal(size(source), [count, 4])
    values = double(source);
elseif isequal(size(source), [count, 1])
    values = repmat(double(source), 1, 4);
elseif isvector(source) && numel(source) == 4
    values = repmat(double(source(:).'), count, 1);
end
end

function value = timeRMS(time, data)
value = NaN(1, 4);
if numel(time) < 2
    return
end
dt = diff(double(time(:)));
valid = isfinite(data(1:end-1, :)) & isfinite(data(2:end, :)) & dt > 0;
energy = 0.5 * (data(1:end-1, :).^2 + data(2:end, :).^2);
energy(~valid) = 0;
duration = sum(dt .* valid, 1);
good = duration > 0;
value(good) = sqrt(sum(dt .* energy(:, good), 1) ./ duration(good));
end
