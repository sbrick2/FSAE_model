function aero = synchronizeAeroParameters(aero)
%SYNCHRONIZEAEROPARAMETERS Install design inputs and refresh derived aero records.
%   ClAScale defaults to the existing 70% realization assumption. Only the
%   design yaw table, scale and front balance independently control lift.

defaults = struct( ...
    "YawAngleGrid", makeRecord([0, 5, 10], "deg", "UserProvided", ...
        "Absolute relative-airflow yaw angles; linear interpolation with endpoint hold."), ...
    "ClADesignYaw", makeRecord([6.4, 5.5, 5.3], "m^2", "UserProvided", ...
        "Design total CLA at 0, 5 and 10 degrees of relative-airflow yaw."), ...
    "ClAScale", makeRecord(0.70, "1", "Estimated", ...
        "Real vehicle CLA = design CLA * ClAScale; preserves the existing 70% assumption."), ...
    "DownforceBalanceFront", makeRecord(0.48, "1", "UserProvided", ...
        "Front axle aerodynamic load fraction; rear fraction is 1 minus this value."));
names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(aero, name)
        aero.(name) = defaults.(name);
    end
end

% Expose each design point as a scalar in the vehicle parameter editor.
pointNames = ["ClADesignYaw0", "ClADesignYaw5", "ClADesignYaw10"];
pointAngles = [0, 5, 10];
for index = 1:numel(pointNames)
    name = pointNames(index);
    if ~isfield(aero, name)
        aero.(name) = makeRecord(aero.ClADesignYaw.Value(index), ...
            "m^2", "UserProvided", ...
            sprintf('Design total CLA at %g degrees of relative-airflow yaw.', pointAngles(index)));
    end
    aero.(name).LowerBound = 0;
    aero.(name).UpperBound = NaN;
end

grid = aero.YawAngleGrid.Value;
design = [aero.ClADesignYaw0.Value, aero.ClADesignYaw5.Value, aero.ClADesignYaw10.Value];
scale = aero.ClAScale.Value;
balance = aero.DownforceBalanceFront.Value;
validateattributes(grid, {'double'}, {'row', 'finite', 'nonnegative'});
validateattributes(design, {'double'}, {'row', 'finite', 'nonnegative'});
assert(numel(grid) == numel(design) && numel(grid) >= 2 && ...
    grid(1) == 0 && all(diff(grid) > 0) && design(1) > 0, ...
    "FSAE:Aero:InvalidYawTable", ...
    "Design CLA and yaw grids must have equal length, start at zero yaw and positive CLA, and increase in yaw.");
validateattributes(scale, {'double'}, {'scalar', 'finite', 'nonnegative'});
validateattributes(balance, {'double'}, {'scalar', 'finite', '>=', 0, '<=', 1});
aero.ClAScale.LowerBound = 0;
aero.ClAScale.UpperBound = NaN;
aero.DownforceBalanceFront.LowerBound = 0;
aero.DownforceBalanceFront.UpperBound = 1;

total = design * scale;
derived = struct( ...
    "ClADesignYaw", design, ...
    "ClATotalYaw", total, ...
    "YawDownforceScale", design / design(1), ...
    "ClAFront", total(1) * balance, ...
    "ClARear", total(1) * (1 - balance), ...
    "DownforceBalanceRear", 1 - balance);
names = fieldnames(derived);
for index = 1:numel(names)
    name = names{index};
    unit = "1";
    if startsWith(name, "ClA")
        unit = "m^2";
    end
    record = makeRecord(derived.(name), unit, "DerivedFromAeroDesignParameters", ...
        "Derived from the 0/5/10 degree design CLA points, ClAScale and DownforceBalanceFront; do not edit independently.");
    record.IsDerived = true;
    aero.(name) = record;
end
end

function record = makeRecord(value, unit, source, notes)
record = struct("Value", value, "LowerBound", NaN, "UpperBound", NaN, ...
    "Unit", char(unit), "Source", char(source), "Confidence", 'Medium', ...
    "LastUpdated", char(datetime("today", "Format", "yyyy-MM-dd")), ...
    "IsMeasured", false, "IsPlaceholder", false, "Notes", char(notes));
end
