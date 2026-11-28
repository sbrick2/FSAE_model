function result = solveSuspensionKinematics(hardpoints, travel_mm, wheelRadius_mm, options)
%SOLVESUSPENSIONKINEMATICS Double-wishbone/tie-rod rigid-body bump sweep.
% Input coordinates/travel/radius and returned lengths are in mm. Internally
% all lengths are converted to m. No Optimization Toolbox is required.
% Positive travel: wheel center up; positive camber: top out; positive toe: in.
% MotionMode="rack-travel": travel_mm denotes rack translation; wheel Z stays
% at its static value. RackDirection uses project X-forward/Y-left/Z-up axes.
arguments
    hardpoints
    travel_mm (:,1) double {mustBeReal,mustBeFinite}
    wheelRadius_mm (1,1) double {mustBeReal,mustBeFinite,mustBePositive} = suspensionWheelDimensions().TireDiameter_mm / 2
    options.MotionMode (1,1) string {mustBeMember(options.MotionMode, ...
        ["wheel-travel","rack-travel"])} = "wheel-travel"
    options.RackDirection (1,3) double {mustBeReal,mustBeFinite} = [0 1 0]
end
rackMotion = options.MotionMode=="rack-travel";
rackDirection = options.RackDirection;
if norm(rackDirection)<1e-12
    error('SuspensionGeometry:RackDirection','齿条方向向量不能为零。');
end
rackDirection = rackDirection/norm(rackDirection);
if istable(hardpoints)
    normalized = readSuspensionHardpoints(hardpoints);
    if numel(normalized.Corners) ~= 1
        error("SuspensionGeometry:SingleCorner", "求解器一次只计算一个车轮。");
    end
    P = normalized.Points{1}{:,{'X','Y','Z'}}/1000;
else
    validateattributes(hardpoints,{'double'},{'real','finite','size',[10 3]});
    P = hardpoints/1000;
end
if isempty(travel_mm) || numel(unique(travel_mm))~=numel(travel_mm)
    error("SuspensionGeometry:Travel", "轮跳采样必须非空且不重复。");
end
schema = suspensionGeometrySchema();
side = sign(P(9,2));
normal = P(10,:)-P(9,:);
if side==0 || norm(normal)<1e-8 || side*normal(2)<=0
    error("SuspensionGeometry:WheelAxis", "轮心 Y 不能为零，WheelAxisPoint 必须位于轮心外侧。");
end
if P(3,3)-P(6,3)<1e-6
    error("SuspensionGeometry:Upright", "上球头 Z 必须高于下球头。");
end
for arm = [1 4]
    a = P(arm+1,:)-P(arm,:);
    b = P(arm+2,:)-P(arm,:);
    if norm(a)<1e-8 || norm(cross(a,b))<1e-7*norm(a)*norm(b)
        error("SuspensionGeometry:Wishbone", "叉臂的三个硬点不能重合或共线。");
    end
end
anchor = P(schema.Anchors,:);
local = P-P(9,:);
linkLength = vecnorm(P(schema.Joints,:)-anchor,2,2);
if any(linkLength<1e-8)
    error("SuspensionGeometry:LinkLength", "叉臂或横拉杆长度不能为零。");
end
scale = max(mean(linkLength),0.05);
rideCenter = P(9,:);
[~,J] = residual(rideCenter,eye(3),0);
if rcond(J)<1e-10
    error("SuspensionGeometry:Singular", "静态几何约束奇异，请检查横拉杆和球头位置。");
end
n = numel(travel_mm);
poses = nan(10,3,n);
rotations = nan(3,3,n);
valid = false(n,1);
constraintError = nan(n,1);
status = repmat("超出可达行程或约束奇异",n,1);
% Sweep outward from the exact ride pose separately for bump and rebound.
for direction = [-1 1]
    indices = find(sign(travel_mm)==direction);
    [~,order] = sort(abs(travel_mm(indices)));
    indices = indices(order);
    center = rideCenter;
    rotation = eye(3);
    currentTravel = 0;
    for k = reshape(indices,1,[])
        target = travel_mm(k)/1000;
        steps = max(1,ceil(abs(target-currentTravel)/0.002));
        targets = linspace(currentTravel,target,steps+1);
        reached = true;
        for sub = 2:numel(targets)
            [centerNext,rotationNext,ok] = solvePose(center,rotation,targets(sub));
            if ~ok
                reached = false;
                break
            end
            center = centerNext;
            rotation = rotationNext;
        end
        if ~reached, break; end
        currentTravel = target;
        storePose(k,center,rotation,target);
    end
end
for k = reshape(find(travel_mm==0),1,[])
    storePose(k,rideCenter,eye(3),0);
end
metrics = nan(n,7);
for k = reshape(find(valid),1,[])
    moved = poses(:,:,k)/1000;
    axisVector = moved(10,:)-moved(9,:);
    axisVector = axisVector/norm(axisVector);
    kingpin = moved(3,:)-moved(6,:);
    vertical = [0 0 1]-axisVector(3)*axisVector;
    vertical = vertical/norm(vertical);
    contact = moved(9,:)-wheelRadius_mm/1000*vertical;
    atContact = moved(6,:) + kingpin*(contact(3)-moved(6,3))/kingpin(3);
    metrics(k,:) = [-atan2d(axisVector(3),norm(axisVector(1:2))), ...
        atan2d(axisVector(1),side*axisVector(2)), ...
        atan2d(-kingpin(1),kingpin(3)), ...
        atan2d(-side*kingpin(2),kingpin(3)), ...
        1000*side*(moved(9,2)-rideCenter(2)), ...
        1000*side*(contact(2)-atContact(2)), ...
        1000*(atContact(1)-contact(1))];
end
curves = array2table([travel_mm,metrics,constraintError],VariableNames= ...
    {'WheelTravel_mm','Camber_deg','ToeIn_deg','Caster_deg','KPI_deg', ...
    'LateralDisplacement_mm','ScrubRadius_mm','MechanicalTrail_mm','ConstraintError_mm'});
curves.Valid = valid;
curves.Status = status;
if rackMotion
    curves.RackDisplacement_mm = travel_mm;
    curves.WheelTravel_mm(:) = 0;
end
result = struct('Curves',curves,'Poses_mm',poses,'Rotations',rotations, ...
    'StaticPoints_mm',P*1000,'WheelRadius_mm',wheelRadius_mm,'MotionMode',options.MotionMode);

    function [f,jacobian] = residual(center, rotation, dz)
        vectors = (rotation*local(schema.Joints,:)')';
        currentAnchor = anchor;
        wheelTravel = dz;
        if rackMotion
            currentAnchor(5,:) = anchor(5,:)+dz*rackDirection;
            wheelTravel = 0;
        end
        delta = vectors+center-currentAnchor;
        distances = vecnorm(delta,2,2);
        directions = delta./max(distances,eps);
        f = [distances-linkLength; center(3)-rideCenter(3)-wheelTravel];
        jacobian = [directions,cross(vectors,directions,2)/scale; 0 0 1 0 0 0];
    end

    function [center,rotation,ok] = solvePose(center,rotation,dz)
        ok = false;
        for iteration = 1:30
            [f,jacobian] = residual(center,rotation,dz);
            if rcond(jacobian)<1e-10, return; end
            if max(abs(f))<1e-9
                moved = (rotation*local')'+center;
                % Keep the initial assembly branch and meaningful wheel angles.
                ok = moved(3,3)>moved(6,3)+1e-6 && ...
                    side*(moved(10,2)-moved(9,2))>1e-8;
                return
            end
            increment = -jacobian\f;
            factor = min([1,0.01/max(norm(increment(1:3)),eps), ...
                0.12*scale/max(norm(increment(4:6)),eps)]);
            accepted = false;
            for backtrack = 1:12
                nextCenter = center+(factor*increment(1:3))';
                nextRotation = rotationMatrix(factor*increment(4:6)/scale)*rotation;
                nextResidual = residual(nextCenter,nextRotation,dz);
                if norm(nextResidual)<norm(f)
                    center = nextCenter;
                    rotation = nextRotation;
                    accepted = true;
                    break
                end
                factor = factor/2;
            end
            if ~accepted, return; end
        end
    end

    function storePose(k,center,rotation,dz)
        moved = P;
        moved(schema.Moving,:) = (rotation*local(schema.Moving,:)')'+center;
        if rackMotion, moved(7,:) = P(7,:)+dz*rackDirection; end
        poses(:,:,k) = 1000*moved;
        rotations(:,:,k) = rotation;
        valid(k) = true;
        constraintError(k) = 1000*max(abs(residual(center,rotation,dz)));
        status(k) = "OK";
    end
end

function rotation = rotationMatrix(vector)
angle = norm(vector);
if angle<1e-14
    rotation = eye(3);
    return
end
axisVector = vector/angle;
crossMatrix = [0 -axisVector(3) axisVector(2); axisVector(3) 0 -axisVector(1); ...
    -axisVector(2) axisVector(1) 0];
rotation = eye(3)+sin(angle)*crossMatrix+(1-cos(angle))*(crossMatrix*crossMatrix);
end
