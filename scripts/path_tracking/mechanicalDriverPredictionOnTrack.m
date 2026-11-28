function [next,d]=mechanicalDriverPredictionOnTrack(x,u,track,dt,p)
%MECHANICALDRIVERPREDICTIONONTRACK Preserve physical heading along the guide.
% Curvature and heading are sampled independently from imported track data.
% Integrate global yaw, then express it in the updated physical track frame.
%#codegen
steps=max(1,ceil(dt/p.IntegrationStep));
[next,d]=mechanicalDriverPrediction(x,u,0,0,dt,p,steps,track);
end
