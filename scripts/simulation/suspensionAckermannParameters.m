function tableData = suspensionAckermannParameters(vehicle)
%SUSPENSIONACKERMANNPARAMETERS Freeze calculated steering curves for the plant.
% Columns: bicycle angle rad, FL rad, FR rad, rack m, enabled.
% Profiles without Ackermann retain the existing scalar-rate steering model.
tableData=[-1 zeros(1,4);1 zeros(1,4)];
if ~isfield(vehicle,'SuspensionKinematics'), return; end
profile=vehicle.SuspensionKinematics;
if ~profile.Enabled || ~isfield(profile,'Ackermann') || isempty(profile.Ackermann), return; end
tableData=createSuspensionAckermannTable(profile.Ackermann);
end
