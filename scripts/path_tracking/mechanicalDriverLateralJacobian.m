function J = mechanicalDriverLateralJacobian(x,d,p)
%MECHANICALDRIVERLATERALJACOBIAN Frozen tire slope for a stiff IMEX step.
% This is a numerical integration Jacobian, not a replacement tire law.
% Loads, longitudinal slip and steering are frozen only in this Jacobian;
% all forces in the right hand side use the nonlinear combined-slip tire.
%#codegen
profile=p.TireProfile; lateral=profile.Lateral; combined=profile.Combined;
loadDelta=(d.NormalLoad-profile.Reference.NormalLoadN)/ ...
    max(profile.Reference.NormalLoadN,1);
pressureDelta=(profile.InputPressurePa-profile.Reference.PressurePa)/ ...
    max(profile.Reference.PressurePa,1);
mu=max(0.05,lateral.Mu0+lateral.MuLoad*loadDelta+ ...
    lateral.MuPressure*pressureDelta+lateral.MuCamber2*d.Camber.^2);
b=lateral.B*(d.SlipAngle+lateral.HorizontalShift+lateral.CamberShift*d.Camber);
shape=b-lateral.E*(b-atan(b));
shapeSlope=lateral.B*(1-lateral.E+lateral.E./(1+b.^2));
combinedScale=(1+(abs(d.SlipRatio)/combined.KappaScale).^combined.Exponent).^ ...
    (-combined.LateralScaleExponent/combined.Exponent);
slope=-d.NormalLoad.*mu.*cos(lateral.C*atan(shape)).* ...
    lateral.C.*shapeSlope./(1+shape.^2).*combinedScale.*p.RoadGrip;
% Only the dissipative slope belongs in the implicit part. The post-peak
% force remains in the explicit nonlinear right hand side.
slope=min(0,slope);
slope(d.NormalLoad<=0)=0;
delta=d.SteerAngle; cs=cos(delta); sn=sin(delta);
ground=d.GroundSpeed;
lat=-sn.*(x(5)-x(4)*p.CornerY)+cs.*(x(3)+x(4)*p.CornerX);
den=sqrt(ground.^2+p.LowSpeedEpsilon^2);
alphaVy=(den.*cs-lat.*ground.*sn./den)./(den.^2+lat.^2);
alphaR=(den.*(p.CornerX.*cs+p.CornerY.*sn)- ...
    lat.*ground.*(p.CornerX.*sn-p.CornerY.*cs)./den)./(den.^2+lat.^2);
momentArm=p.CornerX.*cs+p.CornerY.*sn;
J=[sum(cs.*slope.*alphaVy)/p.Mass, ...
   sum(cs.*slope.*alphaR)/p.Mass-x(5); ...
   sum(momentArm.*slope.*alphaVy)/p.YawInertia, ...
   sum(momentArm.*slope.*alphaR)/p.YawInertia];
end
