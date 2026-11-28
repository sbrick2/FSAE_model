function report = compareTireControlResults(baseline, transient, options)
%COMPARETIRECONTROLRESULTS Qualify a paired MF62/relaxation experiment.
%   Performance differences are descriptive. Qualification uses the existing
%   result-validity and physical-boundary checks, never a guessed lap target.
arguments
    baseline (1, 1) struct
    transient (1, 1) struct
    options.RequireCompletion (1, 1) logical = true
end
checks = struct("BaselineModel", model(baseline) == "mf62", ...
    "TransientModel", model(transient) == "mf62_relaxation", ...
    "SameDriver", isequaln(baseline.Config.Driver, transient.Config.Driver), ...
    "SameTrackConfiguration", isequaln(baseline.Config.Track, transient.Config.Track), ...
    "SameVehicleConfiguration", sameVehicle(baseline.Config.Vehicle, transient.Config.Vehicle), ...
    "SameSimulationSettings", isequaln(baseline.Config.Simulation, transient.Config.Simulation), ...
    "SamePhysicalInputs", sameInputs(baseline, transient), ...
    "BaselineValid", dataValid(baseline, options.RequireCompletion), ...
    "TransientValid", dataValid(transient, options.RequireCompletion), ...
    "BaselineWithinBoundary", flag(baseline, "VehicleEnvelopeWithinBoundary"), ...
    "TransientWithinBoundary", flag(transient, "VehicleEnvelopeWithinBoundary"), ...
    "BaselineDiagnostics", diagnosticAvailable(baseline), ...
    "TransientDiagnostics", diagnosticAvailable(transient));
if options.RequireCompletion
    checks.BaselineCompleted = flag(baseline, "Completed");
    checks.TransientCompleted = flag(transient, "Completed");
end
names = string(fieldnames(checks));
passed = cellfun(@(name) logical(checks.(name)), cellstr(names));
a = measures(baseline);
b = measures(transient);
metrics = string(fieldnames(a));
before = cell2mat(struct2cell(a));
after = cell2mat(struct2cell(b));
comparison = table(metrics, before, after, after - before, ...
    VariableNames = ["Metric", "MF62", "MF62Relaxation", "Difference"]);
report = struct("Passed", all(passed), "Checks", checks, ...
    "FailedChecks", names(~passed), "RequireCompletion", options.RequireCompletion, ...
    "Comparison", comparison, "Interpretation", ...
    "Force differences quantify the steady-state prediction approximation; they are not measured-model errors.");
end

function equal = sameVehicle(a, b)
ignored = {'TireModel', 'RelaxationLengthScale'};
a = rmfield(a, intersect(fieldnames(a), ignored));
b = rmfield(b, intersect(fieldnames(b), ignored));
equal = isequaln(a, b);
end

function valid = dataValid(result, requireCompletion)
valid = flag(result, "Valid");
if ~requireCompletion
    names = {'MissingSignals', 'NonFiniteSignals', 'DimensionIssues'};
    valid = true;
    for index = 1:numel(names)
        valid = valid && isfield(result.Meta, names{index}) && isempty(result.Meta.(names{index}));
    end
end
end

function value = model(result)
value = string(result.Config.Vehicle.TireModel);
end

function value = flag(result, name)
value = isfield(result.Meta, name) && isscalar(result.Meta.(name)) && ...
    logical(result.Meta.(name));
end

function value = diagnosticAvailable(result)
value = isfield(result.Meta, "TirePrediction") && result.Meta.TirePrediction.Available;
end

function equal = sameInputs(a, b)
equal = false;
if ~isfield(a.Meta, "Provenance") || ~isfield(b.Meta, "Provenance")
    return
end
pa = a.Meta.Provenance.EffectiveParameters;
pb = b.Meta.Provenance.EffectiveParameters;
pa = rmfield(pa, intersect(fieldnames(pa), {'TireRelaxation'}));
pb = rmfield(pb, intersect(fieldnames(pb), {'TireRelaxation'}));
sa = a.Meta.Provenance.EffectiveScenario;
sb = b.Meta.Provenance.EffectiveScenario;
trackNames = {'X', 'Y', 'Curvature', 'Heading', 'Length', 'IsClosed', ...
    'LeftHalfWidth', 'RightHalfWidth', 'ReferenceSpeed'};
equal = isequaln(pa, pb) && isequaln(sa.Environment, sb.Environment) && ...
    isequaln(sa.InitialState, sb.InitialState) && ...
    isequaln(a.Meta.Provenance.Source, b.Meta.Provenance.Source);
for index = 1:numel(trackNames)
    name = trackNames{index};
    equal = equal && isfield(sa.Track, name) && isfield(sb.Track, name) && ...
        isequaln(sa.Track.(name), sb.Track.(name));
end
end

function output = measures(result)
output = struct("EventTime", metric(result, "EventTime"), ...
    "LapTime", metric(result, "LapTime"), ...
    "LateralErrorRMS", rmsTime(result.Time, signal(result.Track, "LateralError")), ...
    "SpeedErrorRMS", rmsTime(result.Time, result.Vehicle.Speed - result.Track.ReferenceSpeed), ...
    "YawTrackingErrorRMS", rmsTime(result.Time, signal(result.Controller, "YawRateError")), ...
    "MaximumEnvelopeViolation", metric(result, "MaximumVehicleEnvelopeViolation"), ...
    "FallbackFraction", fraction(result, "FallbackActive"), ...
    "PredictionFeasibleFraction", fraction(result, "PredictionFeasible"), ...
    "SteadyStateFxRMSErrorN", mean(metric(result, "TireSteadyStateFxRMSErrorN")), ...
    "SteadyStateFyRMSErrorN", mean(metric(result, "TireSteadyStateFyRMSErrorN")));
end

function value = metric(result, name)
value = NaN;
if isfield(result.Metrics, name)
    value = double(result.Metrics.(name));
end
end

function value = signal(group, name)
value = [];
if isfield(group, name)
    value = double(group.(name));
end
end

function value = rmsTime(time, data)
value = NaN;
if numel(time) < 2 || numel(data) ~= numel(time) || ~all(isfinite(data))
    return
end
time = double(time(:));
value = sqrt(trapz(time, double(data(:)).^2) / (time(end) - time(1)));
end

function value = fraction(result, name)
value = NaN;
if ~isfield(result, "DriverDebug") || ~isfield(result.DriverDebug, name)
    return
end
data = double(result.DriverDebug.(name)(:));
if numel(data) == numel(result.Time) && numel(data) > 1 && all(isfinite(data))
    dt = diff(double(result.Time(:)));
    value = sum(dt .* data(1:end-1)) / sum(dt);
end
end
