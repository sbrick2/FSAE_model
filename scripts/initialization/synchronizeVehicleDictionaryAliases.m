function updatedNames = synchronizeVehicleDictionaryAliases(designData)
%SYNCHRONIZEVEHICLEDICTIONARYALIASES Sync controller aliases from shared records.
%   Updates existing TorqueVectoring* and UnifiedControl* runtime parameter
%   aliases in the Design Data section so edits to Vehicle, Tire, Powertrain,
%   Battery, Brake or Simulation never leave controller parameters stale.

arguments
    designData (1, 1) Simulink.data.dictionary.Section
end

groups = struct();
for groupName = ["Vehicle", "Tire", "Powertrain", "Battery", "Brake", "Simulation"]
    [value, found] = readEntryIfPresent(designData, groupName);
    if found && isstruct(value)
        groups.(char(groupName)) = value;
    end
end

aliasSpecs = { ...
    "TorqueVectoringControlSampleTime", "Simulation", "TsController"; ...
    "TorqueVectoringWheelbase", "Vehicle", "Wheelbase"; ...
    "TorqueVectoringTrackFront", "Vehicle", "TrackFront"; ...
    "TorqueVectoringTrackRear", "Vehicle", "TrackRear"; ...
    "TorqueVectoringVehicleMass", "Vehicle", "Mass"; ...
    "TorqueVectoringTireEffectiveRadius", "Tire", "EffectiveRadius"; ...
    "TorqueVectoringGearRatio", "Powertrain", "GearRatio"; ...
    "TorqueVectoringGearEfficiency", "Powertrain", "GearEfficiency"; ...
    "TorqueVectoringMotorTorqueLimit", "Powertrain", "MotorTorqueLimit"; ...
    "TorqueVectoringMotorSpeedLimit", "Powertrain", "MotorSpeedLimit"; ...
    "TorqueVectoringInverterEfficiency", "Powertrain", "InverterEfficiency"; ...
    "TorqueVectoringDrivePowerLimit", "Battery", "PowerLimitDrive"; ...
    "TorqueVectoringRegenPowerLimit", "Battery", "PowerLimitRegen"; ...
    "TorqueVectoringBatterySOCUpperLimit", "Battery", "SOCUpperLimit"; ...
    "TorqueVectoringBrakeMaxTorque", "Brake", "MaxTorquePerWheel"; ...
    "TorqueVectoringPowerEpsilon", "Battery", "PowerEpsilon"; ...
    "TorqueVectoringGravity", "Simulation", "Gravity"; ...
    "UnifiedControlSampleTime", "Simulation", "TsController"; ...
    "UnifiedControlVehicleMass", "Vehicle", "Mass"; ...
    "UnifiedControlWheelbase", "Vehicle", "Wheelbase"; ...
    "UnifiedControlCGHeight", "Vehicle", "CGHeight"; ...
    "UnifiedControlStaticLoadDistributionFront", "Vehicle", "StaticLoadDistributionFront"; ...
    "UnifiedControlRollStiffnessDistributionFront", "Vehicle", "RollStiffnessDistributionFront"; ...
    "UnifiedControlTrackFront", "Vehicle", "TrackFront"; ...
    "UnifiedControlTrackRear", "Vehicle", "TrackRear"; ...
    "UnifiedControlTireEffectiveRadius", "Tire", "EffectiveRadius"; ...
    "UnifiedControlLowSpeedEpsilon", "Tire", "LowSpeedEpsilon"; ...
    "UnifiedControlGearRatio", "Powertrain", "GearRatio"; ...
    "UnifiedControlGearEfficiency", "Powertrain", "GearEfficiency"; ...
    "UnifiedControlMotorTorqueLimit", "Powertrain", "MotorTorqueLimit"; ...
    "UnifiedControlMotorSpeedLimit", "Powertrain", "MotorSpeedLimit"; ...
    "UnifiedControlInverterEfficiency", "Powertrain", "InverterEfficiency"; ...
    "UnifiedControlDrivePowerLimit", "Battery", "PowerLimitDrive"; ...
    "UnifiedControlRegenPowerLimit", "Battery", "PowerLimitRegen"; ...
    "UnifiedControlBrakeMaxTorque", "Brake", "MaxTorquePerWheel"; ...
    "UnifiedControlBatterySOCUpperLimit", "Battery", "SOCUpperLimit"; ...
    "UnifiedControlPowerEpsilon", "Battery", "PowerEpsilon"; ...
    "UnifiedControlGravity", "Simulation", "Gravity"};

updatedNames = strings(0, 1);
for row = 1:size(aliasSpecs, 1)
    aliasName = aliasSpecs{row, 1};
    groupName = aliasSpecs{row, 2};
    fieldName = aliasSpecs{row, 3};
    [value, ok] = readGroupField(groups, groupName, fieldName);
    if ok && updateAliasIfPresent(designData, aliasName, value)
        updatedNames(end + 1, 1) = aliasName; %#ok<AGROW>
    end
end

[torqueLimit, hasTorque] = readGroupField(groups, "Powertrain", "MotorTorqueLimit");
[responseTime, hasResponse] = readGroupField(groups, "Powertrain", "MotorResponseTime");
[sampleTime, hasSampleTime] = readGroupField(groups, "Simulation", "TsController");
if hasTorque && hasResponse && hasSampleTime && ...
        max(responseTime, sampleTime) > 0
    rateLimit = torqueLimit / max(responseTime, sampleTime);
    if isfinite(rateLimit) && ...
            updateAliasIfPresent(designData, "UnifiedControlMotorTorqueRateLimit", rateLimit)
        updatedNames(end + 1, 1) = "UnifiedControlMotorTorqueRateLimit";
    end
end

synchronizeVehicle10DOFSuspension(designData, groups);
synchronizeBrakeForcePerPressure(designData, groups);
end

function synchronizeVehicle10DOFSuspension(designData, groups)
[susp, found] = readEntryIfPresent(designData, "Vehicle10DOFSuspension");
if ~found || ~isstruct(susp) || ~isfield(groups, "Vehicle")
    return
end
v = groups.Vehicle;
[mass, okMass] = readGroupField(groups, "Vehicle", "Mass");
[cgh, okCGH] = readGroupField(groups, "Vehicle", "CGHeight");
[distF, okDistF] = readGroupField(groups, "Vehicle", "CGToFrontAxle");
[wb, okWB] = readGroupField(groups, "Vehicle", "Wheelbase");
[trF, okTrF] = readGroupField(groups, "Vehicle", "TrackFront");
[trR, okTrR] = readGroupField(groups, "Vehicle", "TrackRear");
if ~(okMass && okCGH && okDistF && okWB && okTrF && okTrR && wb > 0)
    return
end
[grav, okGrav] = readGroupField(groups, "Simulation", "Gravity");
if ~okGrav || grav <= 0
    grav = 9.80665;
end
susp.Mass = mass;
susp.Gravity = grav;
susp.CGHeight = cgh;
susp.CGToFrontAxle = distF;
susp.Wheelbase = wb;
susp.TrackFront = trF;
susp.TrackRear = trR;

[ir, okIR] = readGroupField(groups, "Vehicle", "InertiaRoll");
if okIR, susp.InertiaRoll = ir; end
[ip, okIP] = readGroupField(groups, "Vehicle", "InertiaPitch");
if okIP, susp.InertiaPitch = ip; end

[wrF, okWrF] = readGroupField(groups, "Vehicle", "WheelRateFront");
[wrR, okWrR] = readGroupField(groups, "Vehicle", "WheelRateRear");
if okWrF && okWrR
    susp.WheelRate = [wrF; wrF; wrR; wrR];
end
[mrF, okMrF] = readGroupField(groups, "Vehicle", "SuspensionLeverageRatioFront");
[mrR, okMrR] = readGroupField(groups, "Vehicle", "SuspensionLeverageRatioRear");
if okMrF && okMrR
    susp.MotionRatio = [mrF; mrF; mrR; mrR];
end
[skF, okSkF] = readGroupField(groups, "Vehicle", "SpringRollStiffnessFront");
[skR, okSkR] = readGroupField(groups, "Vehicle", "SpringRollStiffnessRear");
[tkF, okTkF] = readGroupField(groups, "Vehicle", "RollStiffnessFront");
[tkR, okTkR] = readGroupField(groups, "Vehicle", "RollStiffnessRear");
if okSkF && okSkR && okTkF && okTkR
    susp.AdditionalRollStiffness = max(0.0, ([tkF; tkR] - [skF; skR]) * 180.0 / pi);
end
distR = wb - distF;
staticFront = mass * grav * distR / wb / 2.0;
staticRear = mass * grav * distF / wb / 2.0;
susp.StaticNormalLoad = [staticFront; staticFront; staticRear; staticRear];

setValue(getEntry(designData, "Vehicle10DOFSuspension"), susp);
end

function synchronizeBrakeForcePerPressure(designData, groups)
if ~isfield(groups, "Brake") || ~isfield(groups, "Tire")
    return
end
[effR, okR] = readGroupField(groups, "Tire", "EffectiveRadius");
[kF, okF] = readGroupField(groups, "Brake", "TorquePerPressureFront");
[kR, okKr] = readGroupField(groups, "Brake", "TorquePerPressureRear");
if ~(okR && effR > 0 && okF && okKr)
    return
end
b = groups.Brake;
changed = false;
if isfield(b, "ForcePerPressureFront")
    b.ForcePerPressureFront.Value = kF / effR;
    changed = true;
end
if isfield(b, "ForcePerPressureRear")
    b.ForcePerPressureRear.Value = kR / effR;
    changed = true;
end
if changed
    setValue(getEntry(designData, "Brake"), b);
end
end

function [value, ok] = readGroupField(groups, groupName, fieldName)
value = NaN;
ok = false;
groupKey = char(groupName);
fieldKey = char(fieldName);
if ~isfield(groups, groupKey) || ~isfield(groups.(groupKey), fieldKey)
    return
end
record = groups.(groupKey).(fieldKey);
if isa(record, "Simulink.Parameter")
    candidate = record.Value;
elseif isstruct(record) && isfield(record, "Value")
    candidate = record.Value;
else
    candidate = record;
end
if isnumeric(candidate) && isreal(candidate) && all(isfinite(candidate(:)))
    value = double(candidate);
    ok = true;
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

function updated = updateAliasIfPresent(section, name, value)
updated = false;
try
    entry = getEntry(section, char(name));
catch exception
    if contains(exception.identifier, "EntryNotFound") || ...
            contains(exception.message, "does not exist", IgnoreCase = true)
        return
    end
    rethrow(exception);
end
existing = getValue(entry);
if isa(existing, "Simulink.Parameter")
    existing.Value = value;
    setValue(entry, existing);
else
    setValue(entry, value);
end
updated = true;
end
