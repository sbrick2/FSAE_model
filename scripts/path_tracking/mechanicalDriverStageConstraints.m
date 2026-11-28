function c = mechanicalDriverStageConstraints(x,u,k,left,right,d,p)
%MECHANICALDRIVERSTAGECONSTRAINTS Physical clearance and achievable commands.
% Normalized c <= 0. Report feasibility separately from solver termination.
%#codegen
arm=[p.FrontDistance;p.FrontDistance;-p.RearDistance;-p.RearDistance];
side=[1;-1;1;-1];
half=[p.FrontHalfEnvelope;p.FrontHalfEnvelope; ...
    p.RearHalfEnvelope;p.RearHalfEnvelope];
width=[left;right;left;right];
offset=x(1)+arm*sin(x(2))-0.5*k*arm.^2;
clearance=side.*offset+half*abs(cos(x(2)))+p.BoundaryReserve-width;
forceScale=p.Mass*p.Gravity;
yawScale=forceScale*p.Wheelbase;
forceError=d.Allocation.ForceResidual/forceScale;
yawError=d.Allocation.YawResidual/yawScale;
tireError=d.MaximumWheelForceResidual/forceScale;
c=[clearance; forceError-p.ForceResidualTolerance; ...
    -forceError-p.ForceResidualTolerance; ...
    yawError-p.ForceResidualTolerance;-yawError-p.ForceResidualTolerance; ...
    tireError-p.ForceResidualTolerance;-tireError-p.ForceResidualTolerance; ...
    -d.StationSpeed; abs(x(2))-0.8; ...
    abs(u(1))-p.MaximumSteeringAngle];
end
