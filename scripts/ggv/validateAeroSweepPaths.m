function [legacyAxleSweep, designSweep] = validateAeroSweepPaths(sweptPaths)
%VALIDATEAEROSWEEPPATHS Validate that aero sweep paths do not mix axle and design controls.
arguments
    sweptPaths (:, 1) string
end

legacyAxleSweep = any(ismember(sweptPaths, ["Aero.ClAFront", "Aero.ClARear"]));
designSweep = any(ismember(sweptPaths, [ ...
    "Aero.ClAScale", "Aero.DownforceBalanceFront", ...
    "Aero.ClADesignYaw0", "Aero.ClADesignYaw5", "Aero.ClADesignYaw10"]));
assert(~(legacyAxleSweep && designSweep), ...
    "FSAE:QuasiStatic:ConflictingAeroSweep", ...
    "Sweep either axle CLA values or design scale/balance, not both.");
end
