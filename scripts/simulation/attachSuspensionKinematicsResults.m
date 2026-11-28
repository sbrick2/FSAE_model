function result = attachSuspensionKinematicsResults(result,scenario,parameters,cfg)
%ATTACHSUSPENSIONKINEMATICSRESULTS Record curve provenance and lookup limits.
% RoadHeight is constant in the lap scenario. Use the same deflection formula
% as vehicle10DOFSuspensionDynamics so diagnostics do not require signal logs.
if ~isfield(parameters.Vehicle,'SuspensionKinematics'), return; end
profile=parameters.Vehicle.SuspensionKinematics;
result.Meta.SuspensionKinematics=profile;
if ~profile.Enabled, return; end
if isfield(result.Wheel,'CamberAngle') && ~isempty(result.Wheel.CamberAngle)
    result.Wheel.CamberOutward=result.Wheel.CamberAngle.*[1 -1 1 -1];
end
count=numel(result.Time);
if string(cfg.Vehicle.DynamicsModel)=="7DOF"
    travel=zeros(count,4);
    result.Meta.SuspensionKinematicsMode="static ride height";
elseif isfield(result.Wheel,'SuspensionDeflection') && ...
        ~isempty(result.Wheel.SuspensionDeflection)
    travel=result.Wheel.SuspensionDeflection;
    result.Meta.SuspensionKinematicsMode="dynamic model signal";
else
    fields={'VerticalPosition','RollAngle','PitchAngle'};
    for k=1:numel(fields)
        if ~isfield(result.Vehicle,fields{k}) || isempty(result.Vehicle.(fields{k}))
            result.Meta.SuspensionKinematicsMode="dynamic; travel diagnostics unavailable";
            return
        end
    end
    mechanics=vehicle10DOFSuspensionParameters(parameters.Vehicle10DOFSuspension);
    rear=mechanics(7)-mechanics(6);
    x=[mechanics(6) mechanics(6) -rear -rear];
    y=[mechanics(8)/2 -mechanics(8)/2 mechanics(9)/2 -mechanics(9)/2];
    road=reshape(double(scenario.Environment.RoadHeight),1,4);
    travel=road-result.Vehicle.VerticalPosition-result.Vehicle.RollAngle*y+result.Vehicle.PitchAngle*x;
    result.Meta.SuspensionKinematicsMode="dynamic wheel travel";
end
lower=profile.RuntimeTable(1,1); upper=profile.RuntimeTable(end,1);
result.Wheel.SuspensionDeflection=travel;
result.Wheel.SuspensionLookupClamped=travel<lower | travel>upper;
result.Meta.SuspensionClampedSampleCount=sum(result.Wheel.SuspensionLookupClamped,1);
result.Meta.SuspensionTravelUnit="m";
end
