function [next,d]=mechanicalDriverActuatorPredictionOnTrack(x,u,track,dt,p)
%MECHANICALDRIVERPREDICTIONONTRACK Preserve physical heading along the guide.
% Curvature and heading are sampled independently from imported track data.
% Integrate global yaw, then express it in the updated physical track frame.
%#codegen
integrationStep=p.IntegrationStep;
if numel(x)==26,integrationStep=min(integrationStep,p.WheelIntegrationStep);end
steps=max(1,ceil(dt/integrationStep));
[next,d]=mechanicalDriverActuatorPrediction(x,u,0,0,dt,p,steps,track);
end

