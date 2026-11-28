function tableData = suspensionKinematicsParameters(vehicle)
%SUSPENSIONKINEMATICSPARAMETERS Evaluate numeric constant outside compiled code.
% Columns: travel m, 4 cambers rad, 4 steering corrections rad, enabled.
tableData=[-1 zeros(1,9); 1 zeros(1,9)];
if ~isfield(vehicle,'SuspensionKinematics') || ~vehicle.SuspensionKinematics.Enabled
    return
end
tableData=vehicle.SuspensionKinematics.RuntimeTable;
assert(isa(tableData,'double') && isreal(tableData) && ...
    size(tableData,2)==10 && size(tableData,1)>=3 && all(isfinite(tableData),'all') && ...
    all(diff(tableData(:,1))>0) && all(tableData(:,10)==1), ...
    'FSAE:SuspensionKinematics:InvalidTable','Invalid numeric suspension lookup table.');
end
