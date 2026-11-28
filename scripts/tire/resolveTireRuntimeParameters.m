function parameters = resolveTireRuntimeParameters(parameters, cfg, options)
%RESOLVETIRERUNTIMEPARAMETERS Freeze dictionary defaults and apply run overrides.
%   Existing fields take priority over the dictionary. RelaxationLengthScale
%   scales [longitudinal, lateral] lengths only for this SimulationInput.
arguments
    parameters (1, 1) struct
    cfg (1, 1) struct
    options.DictionaryPath (1, 1) string = string(fullfile( ...
        fileparts(fileparts(fileparts(mfilename("fullpath")))), "data", "VehicleData.sldd"))
end
model = lower(string(cfg.Vehicle.TireModel));
names = strings(1, 0);
if any(model == ["mf62", "mf62_relaxation"])
    names = "TireMFParameters";
elseif model == "ttc_map"
    names = ["TireMapPoints", "TireMapForces", "TireMapScale", ...
        "TireMapLowerBound", "TireMapUpperBound"];
end
if model == "mf62_relaxation"
    names(end + 1) = "TireRelaxation";
end
missing = names(~isfield(parameters, cellstr(names)));
if ~isempty(missing)
    dictionary = Simulink.data.dictionary.open(options.DictionaryPath);
    cleanup = onCleanup(@() close(dictionary));
    section = getSection(dictionary, "Design Data");
    for name = missing
        parameters.(name) = getValue(getEntry(section, name));
    end
end
if model == "mf62_relaxation"
    scale = [1, 1];
    if isfield(cfg.Vehicle, "RelaxationLengthScale")
        scale = double(cfg.Vehicle.RelaxationLengthScale);
    end
    validateattributes(scale, {'double'}, {'vector', 'numel', 2, 'finite', 'positive'});
    previousScale = [1, 1];
    if isfield(parameters.TireRelaxation, "AppliedLengthScale")
        previousScale = double(parameters.TireRelaxation.AppliedLengthScale);
    end
    validateattributes(previousScale, {'double'}, {'vector', 'numel', 2, 'finite', 'positive'});
    parameters.TireRelaxation.SigmaXM = parameters.TireRelaxation.SigmaXM * scale(1) / previousScale(1);
    parameters.TireRelaxation.SigmaYM = parameters.TireRelaxation.SigmaYM * scale(2) / previousScale(2);
    parameters.TireRelaxation.AppliedLengthScale = reshape(scale, 1, 2);
end
end
