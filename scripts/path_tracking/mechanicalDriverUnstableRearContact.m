function unstable=mechanicalDriverUnstableRearContact(contact,p)
%MECHANICALDRIVERUNSTABLEREARCONTACT Detect negative rear cornering stiffness.
% The actual tire curve supplies the boundary; no fixed sideslip angle is
% substituted for its load/camber/combined-slip mechanical behavior.
%#codegen
lateral=p.TireProfile.Lateral;
angle=contact.SlipAngle(3:4)+lateral.HorizontalShift+ ...
    lateral.CamberShift*contact.Camber(3:4);
b=lateral.B*angle;shape=b-lateral.E*(b-atan(b));
derivativeSign=cos(lateral.C*atan(shape)).*(1-lateral.E+lateral.E./(1+b.^2));
unstable=any(contact.NormalLoad(3:4)>=p.MinimumNormalLoad & derivativeSign<0);
end
