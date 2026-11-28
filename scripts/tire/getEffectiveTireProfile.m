function profile = getEffectiveTireProfile(parameters)
%GETEFFECTIVETIREPROFILE Prefer the profile frozen for this run.
arguments
    parameters (1, 1) struct
end
if isfield(parameters, "TireSelectedProfile")
    profile = parameters.TireSelectedProfile;
else
    profile = getSelectedTireProfile();
end
end
