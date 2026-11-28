function parameters = installTireRelaxationData(options)
%INSTALLTIRERELAXATIONDATA Install the optional MF62 relaxation parameters.
%   Preserves the active tire mode. Re-run fitTireRelaxationData to regenerate
%   the calibration from the locally available TTC runs.
arguments
    options.ProjectRoot (1,1) string = string(fileparts(fileparts(fileparts(mfilename('fullpath')))))
end
root = options.ProjectRoot;
file = fullfile(root,'data','TireData','relaxation','TireRelaxationData.mat');
assert(isfile(file),'FSAE:TireRelaxation:MissingCalibration', ...
    'Run fitTireRelaxationData before installing the relaxation model.');
loaded = load(file,'result');
parameters = loaded.result.Parameters;
assert(all(diff(parameters.NormalLoadN)>0) && ...
    all(isfinite([parameters.SigmaXM;parameters.SigmaYM])) && ...
    all([parameters.SigmaXM;parameters.SigmaYM]>0) && ...
    isfinite(parameters.MinimumSpeedMps) && parameters.MinimumSpeedMps>0, ...
    'FSAE:TireRelaxation:Parameters','Invalid relaxation parameters.');
dictionary = Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup = onCleanup(@() close(dictionary));
section = getSection(dictionary,'Design Data');
try
    entry = getEntry(section,'TireRelaxation');
catch exception
    if contains(exception.identifier,'EntryNotFound') || ...
            contains(exception.message,'does not exist','IgnoreCase',true)
        addEntry(section,'TireRelaxation',parameters);
        entry = getEntry(section,'TireRelaxation');
    else
        rethrow(exception);
    end
end
setValue(entry,parameters);
selection = getValue(getEntry(section,'TireSelection'));
selection.ModelModeMeaning = ...
    "0=TireSimple, 1=TireMF62, 2=TireTTCMap, 3=TireMF62Relaxation";
setValue(getEntry(section,'TireSelection'),selection);
saveChanges(dictionary);
end
