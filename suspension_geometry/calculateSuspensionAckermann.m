function analysis = calculateSuspensionAckermann(data,rack_mm,options)
%CALCULATESUSPENSIONACKERMANN Solve both front suspensions as a rack translates.
% Rack displacement is in mm, wheel travel is fixed at zero. Static toe is
% subtracted before computing the geometric Ackermann percentage.
arguments
    data (1,1) struct
    rack_mm (:,1) double {mustBeReal,mustBeFinite}
    options.MirrorMissingCorners (1,1) logical = false
    options.RackDirection (1,3) double {mustBeReal,mustBeFinite} = [0 1 0]
    options.Wheelbase_mm (1,1) double = NaN
    options.TrackFront_mm (1,1) double = NaN
    options.Radius_mm (:,1) double {mustBeReal,mustBeFinite,mustBePositive} = []
    options.InitialCamber_deg (:,1) double {mustBeReal,mustBeFinite} = []
    options.InitialToe_deg (:,1) double {mustBeReal,mustBeFinite} = []
end
count = numel(data.Corners);
dimensions = suspensionWheelDimensions();
radii = options.Radius_mm; camber = options.InitialCamber_deg; toe = options.InitialToe_deg;
if isempty(radii), radii = repmat(dimensions.TireDiameter_mm/2,count,1); end
if isempty(camber), camber = zeros(count,1); end
if isempty(toe), toe = zeros(count,1); end
assert(numel(radii)==count && numel(camber)==count && numel(toe)==count, ...
    'SuspensionGeometry:SettingsSize','每个已有车轮都需要对应的半径和初始角度。');
assert(norm(options.RackDirection)>1e-12,'SuspensionGeometry:RackDirection', ...
    '齿条方向向量不能为零。');
direction = options.RackDirection/norm(options.RackDirection);
rack = unique([rack_mm;0]);
assert(numel(rack)>=3,'SuspensionGeometry:RackRange','齿条扫描至少需要三个不同采样点。');
corners = ["FL";"FR"]; points = cell(2,1); solved = points;
mirrored = false(2,1); sourceCorners = strings(2,1); assumedAxis = false(2,1);
for wheel = 1:2
    index = find(data.Corners==corners(wheel),1);
    if isempty(index)
        index = find(data.Corners==corners(3-wheel),1);
        assert(options.MirrorMissingCorners && ~isempty(index), ...
            'SuspensionGeometry:MissingFrontCorner', ...
            '阿克曼计算需要 FL / FR 硬点；只有单侧时请明确勾选左右对称镜像。');
        mirrored(wheel) = true;
    end
    xyz = data.Points{index}{:,{'X','Y','Z'}};
    if ~data.AxisProvided(index)
        side = sign(xyz(9,2));
        normal = [cosd(camber(index))*sind(toe(index)), ...
            side*cosd(camber(index))*cosd(toe(index)),-sind(camber(index))];
        xyz(10,:) = xyz(9,:)+100*normal;
        assumedAxis(wheel) = true;
    end
    if mirrored(wheel), xyz(:,2) = -xyz(:,2); end
    points{wheel} = xyz;
    solved{wheel} = solveSuspensionKinematics(xyz,rack,radii(index), ...
        MotionMode="rack-travel",RackDirection=direction);
    sourceCorners(wheel) = data.Corners(index);
end
wheelbase = options.Wheelbase_mm;
if isnan(wheelbase)
    rear = find(startsWith(data.Corners,"R"));
    assert(~isempty(rear),'SuspensionGeometry:Wheelbase', ...
        '缺少后悬轮心，无法推算轴距，请在阿克曼页填写轴距。');
    rearX = zeros(numel(rear),1);
    for k=1:numel(rear), rearX(k)=data.Points{rear(k)}.X(9); end
    wheelbase = mean([points{1}(9,1) points{2}(9,1)])-mean(rearX);
end
track = options.TrackFront_mm;
if isnan(track), track = points{1}(9,2)-points{2}(9,2); end
assert(isreal(wheelbase) && isfinite(wheelbase) && wheelbase>0, ...
    'SuspensionGeometry:Wheelbase','轴距必须是大于零的有限数值（mm）。');
assert(isreal(track) && isfinite(track) && track>0, ...
    'SuspensionGeometry:Track','前轮距必须是大于零的有限数值（mm）。');
zero = find(rack==0,1);
left = -solved{1}.Curves.ToeIn_deg;
right = solved{2}.Curves.ToeIn_deg;
staticSteer = [left(zero) right(zero)];
left = left-staticSteer(1); right = right-staticSteer(2);
metrics = suspensionAckermannMetrics(left,right,wheelbase,track);
curves = [table(rack,VariableNames={'RackDisplacement_mm'}),metrics.Curves];
curves.Valid = solved{1}.Curves.Valid & solved{2}.Curves.Valid;
curves.ConstraintError_mm = max([solved{1}.Curves.ConstraintError_mm ...
    solved{2}.Curves.ConstraintError_mm],[],2);
analysis = struct('Curves',curves,'Wheelbase_mm',wheelbase,'TrackFront_mm',track, ...
    'RackDirection',direction,'StaticSteer_deg',staticSteer,'ModelFit',metrics.ModelFit, ...
    'MinimumRateAngle_deg',metrics.MinimumRateAngle_deg,'CornerResults',{solved}, ...
    'Source',data.Source,'SourceCorners',sourceCorners,'MirroredCorners',corners(mirrored), ...
    'AxisFromInitialAngles',assumedAxis,'RackUnit',"mm",'AngleUnit',"deg", ...
    'SteerConvention',"Left positive; static toe removed", ...
    'PercentageConvention',"100*L/T*(cot(abs(outer))-cot(abs(inner)))");
end
