function parameters = applySuspensionKinematicsConfig(parameters,cfg)
%APPLYSUSPENSIONKINEMATICSCONFIG Apply per-run curves without writing the dictionary.
arguments
    parameters (1,1) struct
    cfg (1,1) struct
end
selection=cfg.Vehicle;
if isfield(selection,'UseSuspensionKinematics')
    validateattributes(selection.UseSuspensionKinematics,{'logical'},{'scalar'});
end
if isfield(selection,'SuspensionKinematicsFile')
    validateattributes(string(selection.SuspensionKinematicsFile),{'string'},{'scalar'});
end
if isfield(selection,'SuspensionKinematicsFile') && ...
        strlength(string(selection.SuspensionKinematicsFile))>0
    parameters.Vehicle.SuspensionKinematics= ...
        loadSuspensionKinematicsProfile(string(selection.SuspensionKinematicsFile));
end
if isfield(selection,'UseSuspensionKinematics') && ~selection.UseSuspensionKinematics
    if isfield(parameters.Vehicle,'SuspensionKinematics')
        parameters.Vehicle.SuspensionKinematics.Enabled=false;
    end
end
if isfield(parameters.Vehicle,'SuspensionKinematics')
    validateSuspensionKinematicsProfile(parameters.Vehicle.SuspensionKinematics);
end
end
