function selection = selectTireProfile(profileName, modelMode, options)
%SELECTTIREPROFILE Select an installed tire profile and tire model mode.

arguments
    profileName (1, 1) string
    modelMode (1, 1) double {mustBeInteger, mustBeBetween(modelMode, 0, 3)}
    options.ConfirmVehicleSelection (1, 1) logical = false
    options.DictionaryPath (1, 1) string = defaultDictionaryPath()
    options.UpdateVehicleRadius (1, 1) logical = false
    options.DatabasePath (1, 1) string = ""
end

dictionary = Simulink.data.dictionary.open(options.DictionaryPath);
cleanup = onCleanup(@() close(dictionary));
designData = getSection(dictionary, "Design Data");
if strlength(options.DatabasePath) > 0 || ~exist(designData, "TireDatabase")
    database = loadTireDatabase(DatabasePath = options.DatabasePath);
else
    database = getValue(getEntry(designData, "TireDatabase"));
end
names = string({database.Profiles.Name});
index = find(names == profileName, 1);
assert(~isempty(index), "FSAE:TireModel:UnknownProfile", ...
    "Unknown TireModel tire profile '%s'. Available profiles: %s", ...
    profileName, strjoin(names, ", "));
profile = database.Profiles(index);

[effectiveRadiusM, unloadedRadiusM] = resolveTireProfileRadii(profile);
if options.UpdateVehicleRadius
    synchronizeVehicleTireRadii(designData, effectiveRadiusM, unloadedRadiusM);
end

selection = struct( ...
    ProfileIndex = uint16(index), ...
    ProfileName = profile.Name, ...
    TireID = profile.TireID, ...
    ModelMode = uint8(modelMode), ...
    ModelModeMeaning = "0=TireSimple, 1=TireMF62, 2=TireTTCMap, 3=TireMF62Relaxation", ...
    VehicleSelectionConfirmed = options.ConfirmVehicleSelection, ...
    RadiusSynchronized = logical(options.UpdateVehicleRadius), ...
    EffectiveRadiusM = effectiveRadiusM, ...
    UnloadedRadiusM = unloadedRadiusM, ...
    Notes = selectionNotes(options.ConfirmVehicleSelection, profile.Name));
setValue(getEntry(designData, "TireSelectedProfile"), profile);
setValue(getEntry(designData, "TireSelection"), selection);
setTireModelRuntimeData(designData, profile);
saveChanges(dictionary);
clear getSelectedTireProfile evaluateTireMF62Vector evaluateTTCMapVector
end

function synchronizeVehicleTireRadii(designData, effectiveRadiusM, unloadedRadiusM)
[tireGroup, found] = readEntryIfPresent(designData, "Tire");
if found && isstruct(tireGroup) && isscalar(tireGroup)
    prevUnloaded = NaN;
    if isfield(tireGroup, "UnloadedRadius") && isstruct(tireGroup.UnloadedRadius) && ...
            isfield(tireGroup.UnloadedRadius, "Value") && isfinite(tireGroup.UnloadedRadius.Value) && ...
            tireGroup.UnloadedRadius.Value > 0
        prevUnloaded = double(tireGroup.UnloadedRadius.Value);
    end
    if isfield(tireGroup, "EffectiveRadius")
        tireGroup.EffectiveRadius = updateRadiusRecord(tireGroup.EffectiveRadius, effectiveRadiusM);
    end
    if isfield(tireGroup, "UnloadedRadius")
        tireGroup.UnloadedRadius = updateRadiusRecord(tireGroup.UnloadedRadius, unloadedRadiusM);
    end
    if isfield(tireGroup, "WheelInertia") && isfinite(prevUnloaded) && prevUnloaded > 0 && ...
            abs(unloadedRadiusM - prevUnloaded) > 1e-6
        % Scale nominal wheel+tire rotational inertia approximately by radius squared
        tireGroup.WheelInertia = updateRadiusRecord(tireGroup.WheelInertia, ...
            double(tireGroup.WheelInertia.Value) * (unloadedRadiusM / prevUnloaded)^2);
    end
    setValue(getEntry(designData, "Tire"), tireGroup);
end

if exist("synchronizeVehicleDictionaryAliases", "file") == 2
    synchronizeVehicleDictionaryAliases(designData);
else
    for aliasName = ["TorqueVectoringTireEffectiveRadius", "UnifiedControlTireEffectiveRadius"]
        updateNumericEntryIfPresent(designData, aliasName, effectiveRadiusM);
    end
end
end

function record = updateRadiusRecord(record, value)
if ~(isstruct(record) && isscalar(record) && isfield(record, "Value"))
    record = value;
    return
end
record.Value = value;
if isfield(record, "LowerBound") && isnumeric(record.LowerBound) && isscalar(record.LowerBound)
    lb = double(record.LowerBound);
    if isfinite(lb) && (value < lb || (isfield(record, "UpperBound") && lb == double(record.UpperBound)))
        record.LowerBound = min([lb, 0.15, value]);
    end
end
if isfield(record, "UpperBound") && isnumeric(record.UpperBound) && isscalar(record.UpperBound)
    ub = double(record.UpperBound);
    if isfinite(ub) && (value > ub || (isfield(record, "LowerBound") && ub == double(record.LowerBound)))
        record.UpperBound = max([ub, 0.35, value]);
    end
end
if isfield(record, "LastUpdated")
    record.LastUpdated = char(datetime("today", Format = "yyyy-MM-dd"));
end
end

function [value, found] = readEntryIfPresent(section, name)
value = [];
found = false;
try
    entry = getEntry(section, char(name));
    value = getValue(entry);
    found = true;
catch exception
    if ~(contains(exception.identifier, "EntryNotFound") || ...
            contains(exception.message, "does not exist", IgnoreCase = true))
        rethrow(exception);
    end
end
end

function updateNumericEntryIfPresent(section, name, value)
[existing, found] = readEntryIfPresent(section, name);
if ~found
    return
end
if isa(existing, "Simulink.Parameter")
    existing.Value = value;
    setValue(getEntry(section, char(name)), existing);
elseif isnumeric(existing)
    setValue(getEntry(section, char(name)), value);
end
end

function notes = selectionNotes(confirmed, profileName)
if confirmed
    notes = "Compound and rim selection explicitly confirmed by user.";
else
    notes = string(profileName) + " selected; compound and rim are not confirmed.";
end
end

function path = defaultDictionaryPath()
root = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
path = fullfile(root, "data", "VehicleData.sldd");
end
