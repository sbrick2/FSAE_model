function [angles,rackDisplacement,rangeClamped] = fsaeWheelSteerAngles( ...
        rackAngle, wheelbase, trackFront, ackermannRate, steeringTable)
%FSAEWHEELSTEERANGLES Convert equivalent bicycle angle to four wheel angles.
%   [FL; FR; RL; RR], radians. A missing Ackermann calibration uses ideal
%   rolling geometry, not parallel steering. Finite zero retains parallel
%   steering; finite rates interpolate from parallel to ideal geometry.
%   An enabled fifth-argument table takes priority over the scalar rate and
%   reproduces the solved FL/FR linkage curves. Requests clip to valid travel.
%#codegen
rackDisplacement = 0;
rangeClamped = false;
if ~isfinite(rackAngle)
    rackAngle = 0;
end
if nargin>=5 && steeringTable(1,5)>0.5
    count=size(steeringTable,1);
    query=min(steeringTable(count,1),max(steeringTable(1,1),rackAngle));
    rangeClamped=query~=rackAngle;
    lower=1; upper=count;
    while upper-lower>1
        middle=floor((lower+upper)/2);
        if query<steeringTable(middle,1), upper=middle; else, lower=middle; end
    end
    fraction=(query-steeringTable(lower,1))/ ...
        (steeringTable(upper,1)-steeringTable(lower,1));
    values=steeringTable(lower,2:4)+fraction* ...
        (steeringTable(upper,2:4)-steeringTable(lower,2:4));
    angles=[values(1);values(2);0;0];
    rackDisplacement=values(3);
    return
end
if ~isfinite(ackermannRate)
    ackermannRate = 1;
end
ratio = min(1, max(0, ackermannRate));
curvature = tan(rackAngle) / max(abs(wheelbase), 1e-6);
idealLeft = atan2(tan(rackAngle), 1 - 0.5 * trackFront * curvature);
idealRight = atan2(tan(rackAngle), 1 + 0.5 * trackFront * curvature);
angles = [rackAngle + ratio * (idealLeft - rackAngle); ...
    rackAngle + ratio * (idealRight - rackAngle); 0; 0];
end
