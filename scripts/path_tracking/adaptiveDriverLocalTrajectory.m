function trajectory = adaptiveDriverLocalTrajectory(track, index, fraction, ...
    blend, speed, powertrain, config)
%ADAPTIVEDRIVERLOCALTRAJECTORY Replan a reachable speed on the tracked path.
%   All arrays use physical centreline station. The backward pass uses the
%   executable brake bound, and the forward pass uses motor/power capacity.
%   Negative v^2 gradients remain negative acceleration references.
prediction = config.Prediction;
count = 128;
distance = min(config.SpeedPreviewDistance, max(45, ...
    speed^2/(2*max(config.PlanningDeceleration,0.1)) + ...
    speed*prediction.ResponseTime + 15));
spacing = max(config.SpeedPreviewStep, distance/(count-1));
trajectory = struct('Spacing',spacing, 'Curvature',zeros(count,1), ...
    'Speed',zeros(count,1), 'Acceleration',zeros(count,1), ...
    'LeftWidth',zeros(count,1), 'RightWidth',zeros(count,1));
n = min(double(track.SampleCount),numel(track.X));
hasProfile = any(track.ReferenceSpeed(1:n)>0);
closedSpeed = logical(track.IsClosed) && ...
    abs(track.ReferenceSpeed(1)^2-track.ReferenceSpeed(n)^2) <= ...
    2*config.PlanningDeceleration*track.SampleDistance;
for j = 1:count
    station = (j-1)*spacing;
    [i,f,k] = coordinate(index,fraction,station,track.SampleDistance,n,track.IsClosed);
    physical = lerp(track.Curvature(i),track.Curvature(k),f);
    reference = lerp(track.ReferenceCurvature(i),track.ReferenceCurvature(k),f);
    trajectory.Curvature(j) = lerp(physical,reference,blend);
    trajectory.LeftWidth(j) = lerp(track.LeftHalfWidth(i),track.LeftHalfWidth(k),f);
    trajectory.RightWidth(j) = lerp(track.RightHalfWidth(i),track.RightHalfWidth(k),f);
    if blend > 0
        heading = track.Heading(i)+f*atan2( ...
            sin(track.Heading(k)-track.Heading(i)), ...
            cos(track.Heading(k)-track.Heading(i)));
        offsetX = lerp(track.ReferenceX(i)-track.X(i), ...
            track.ReferenceX(k)-track.X(k),f);
        offsetY = lerp(track.ReferenceY(i)-track.Y(i), ...
            track.ReferenceY(k)-track.Y(k),f);
        offset = blend*(-offsetX*sin(heading)+offsetY*cos(heading));
        trajectory.LeftWidth(j) = trajectory.LeftWidth(j)-offset;
        trajectory.RightWidth(j) = trajectory.RightWidth(j)+offset;
    end
    % Protect curvature magnitude without changing the steering geometry.
    curvatureBound = abs(trajectory.Curvature(j));
    window=min(20,max(config.CurvatureFilterHalfWindow,ceil(0.5*spacing/track.SampleDistance)));
    for offset = -window:window
        if track.IsClosed
            neighbor = mod(i + offset - 1, n) + 1;
        else
            neighbor = max(1,min(n,i+offset));
        end
        curvatureBound = max(curvatureBound,abs(lerp( ...
            track.Curvature(neighbor),track.ReferenceCurvature(neighbor),blend)));
    end
    ceiling = min(config.MaximumSpeed, sqrt(config.LateralAccelerationLimit/ ...
        max(config.CurvatureSafetyFactor*curvatureBound,1e-6))*config.SpeedSafetyFactor);
    if hasProfile
        [si,sf,sk] = coordinate(index,fraction,station,track.SampleDistance,n,closedSpeed);
        ceiling = min(ceiling,max(0,lerp(track.ReferenceSpeed(si),track.ReferenceSpeed(sk),sf)));
    end
    trajectory.Speed(j) = ceiling;
end
for j = count-1:-1:1
    candidate = trajectory.Speed(j);
    decel = min(config.PlanningDeceleration,config.MaximumDeceleration);
    % Load transfer depends on the deceleration being planned. Iterate the
    % same quasi-static load equation as the executor, without a brake floor.
    for iteration = 1:4
        ay = min(config.LateralAccelerationLimit, ...
            candidate^2*abs(trajectory.Curvature(j)));
        [lower,~] = adaptiveDriverLongitudinalBounds(candidate,-decel,ay, ...
            powertrain.BatterySOC,zeros(4,1),Inf,prediction);
        decel = min(config.PlanningDeceleration,min(config.MaximumDeceleration,-lower));
        candidate = min(trajectory.Speed(j),sqrt(max(0, ...
            trajectory.Speed(j+1)^2+2*decel*spacing)));
    end
    trajectory.Speed(j) = candidate;
end
% Reserve the response distance once along a descending trajectory.
reachable = trajectory.Speed;
for j = 1:count-1
    delayed = min(count,j+reachable(j)*prediction.ResponseTime/spacing);
    lo = min(count-1,floor(delayed));
    trajectory.Speed(j) = min(reachable(j),lerp(reachable(lo), ...
        reachable(lo+1),delayed-lo));
end
for j = 1:count-1
    ay = trajectory.Speed(j)^2*abs(trajectory.Curvature(j));
    [~,upper] = adaptiveDriverLongitudinalBounds(trajectory.Speed(j),0,ay, ...
        powertrain.BatterySOC,zeros(4,1),Inf,prediction);
    upper = min(upper,config.MaximumAcceleration);
    trajectory.Speed(j+1) = min(trajectory.Speed(j+1), ...
        sqrt(max(0,trajectory.Speed(j)^2+2*upper*spacing)));
    trajectory.Acceleration(j) = (trajectory.Speed(j+1)^2- ...
        trajectory.Speed(j)^2)/(2*spacing);
end
trajectory.Acceleration(count) = trajectory.Acceleration(count-1);
end

function [index,fraction,next] = coordinate(base,f,offset,spacing,n,closed)
position = base-1+f+offset/max(spacing,1e-6);
if closed
    position = mod(position,n);
else
    position = min(n-1,max(0,position));
end
index = floor(position)+1;
fraction = position-floor(position);
next = index+1;
if next>n
    next = n;
    if closed
        next=1;
    end
end
end

function result = lerp(a,b,f)
result=a+f*(b-a);
end
