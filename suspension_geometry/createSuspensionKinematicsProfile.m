function profile = createSuspensionKinematicsProfile(data, travel_mm, options)
%CREATESUSPENSIONKINEMATICSPROFILE Build an SI four-wheel vehicle lookup package.
arguments
    data (1,1) struct
    travel_mm (:,1) double {mustBeReal,mustBeFinite} = (-50:2:50)'
    options.MirrorMissingCorners (1,1) logical = false
    options.Radius_mm (:,1) double {mustBeReal,mustBeFinite,mustBePositive} = []
    options.InitialCamber_deg (:,1) double {mustBeReal,mustBeFinite} = []
    options.InitialToe_deg (:,1) double {mustBeReal,mustBeFinite} = []
end
count = numel(data.Corners);
radii = options.Radius_mm; camber = options.InitialCamber_deg; toe = options.InitialToe_deg;
if isempty(radii)
    radii = zeros(count,1);
    for k=1:count, radii(k)=data.Points{k}.Z(9); end
end
if isempty(camber), camber = zeros(count,1); end
if isempty(toe), toe = zeros(count,1); end
assert(numel(radii)==count && numel(camber)==count && numel(toe)==count, ...
    'SuspensionGeometry:SettingsSize','每个已有车轮都需要对应的半径和初始角度。');
assert(all(radii>0),'SuspensionGeometry:Radius','轮胎半径必须为正。');
travel = unique([travel_mm;0]);
wheelOrder = ["FL";"FR";"RL";"RR"];
solved = cell(4,1); hardpoints = cell(4,1);
sourceCorners = strings(4,1); mirrored = false(4,1); assumedAxis = false(4,1);
wheelRadii = zeros(4,1);
for wheel=1:4
    index = find(data.Corners==wheelOrder(wheel),1);
    if isempty(index)
        counterpart = wheelOrder(wheel);
        if endsWith(counterpart,'L'), counterpart=regexprep(counterpart,'L$','R');
        else, counterpart=regexprep(counterpart,'R$','L'); end
        index = find(data.Corners==counterpart,1);
        assert(options.MirrorMissingCorners && ~isempty(index), ...
            'SuspensionGeometry:MissingCorner', ...
            '缺少 %s 硬点。请提供该侧数据，或显式启用左右对称镜像；缺失车轴不能推测。',wheelOrder(wheel));
        mirrored(wheel)=true;
    end
    points = data.Points{index};
    xyz = points{:,{'X','Y','Z'}};
    if ~data.AxisProvided(index)
        side = sign(xyz(9,2));
        normal = [cosd(camber(index))*sind(toe(index)), ...
            side*cosd(camber(index))*cosd(toe(index)),-sind(camber(index))];
        xyz(10,:) = xyz(9,:)+100*normal;
        assumedAxis(wheel)=true;
    end
    if mirrored(wheel), xyz(:,2)=-xyz(:,2); end
    points{:,{'X','Y','Z'}}=xyz;
    wheelRadii(wheel)=radii(index);
    solved{wheel}=solveSuspensionKinematics(points,travel,radii(index));
    hardpoints{wheel}=points;
    hardpoints{wheel}.Corner=repmat(wheelOrder(wheel),height(points),1);
    sourceCorners(wheel)=data.Corners(index);
end
% Retain only the common contiguous assembly branch around ride height.
valid = true(numel(travel),1);
for wheel=1:4, valid = valid & solved{wheel}.Curves.Valid; end
zero = find(travel==0,1); first=zero; last=zero;
while first>1 && valid(first-1), first=first-1; end
while last<numel(travel) && valid(last+1), last=last+1; end
indices = first:last;
assert(numel(indices)>=3,'SuspensionGeometry:ProfileTravel', ...
    '四轮共同可达行程不足三个采样点，不能生成整车曲线包。');
runtime = zeros(numel(indices),10);
runtime(:,1)=travel(indices)/1000;
runtime(:,10)=1;
side = [1;-1;1;-1];
for wheel=1:4
    curves=solved{wheel}.Curves;
    runtime(:,1+wheel)=deg2rad(curves.Camber_deg(indices));
    runtime(:,5+wheel)=-side(wheel)*deg2rad(curves.ToeIn_deg(indices));
end
profile = struct('SchemaVersion',"1.0",'Enabled',true,'WheelOrder',wheelOrder, ...
    'RuntimeTable',runtime,'LengthUnit',"m",'AngleUnit',"rad", ...
    'CoordinateSystem',"X forward / Y left / Z up",'Source',data.Source, ...
    'CamberConvention',"table: top outward; tire output: top toward +Y", ...
    'InputConvention',data.Convention,'IsExample',data.IsExample, ...
    'SourceCorners',sourceCorners,'MirroredCorners',wheelOrder(mirrored), ...
    'AxisFromInitialAngles',assumedAxis,'Radius_mm',wheelRadii, ...
    'InitialCamber_deg',camber,'InitialToe_deg',toe, ...
    'Hardpoints_mm',vertcat(hardpoints{:}),'CornerResults',{solved}, ...
    'RequestedTravel_m',[min(travel) max(travel)]/1000, ...
    'ValidTravel_m',runtime([1 end],1)', ...
    'TrimmedInvalidTravel',numel(indices)<numel(travel), ...
    'CreatedAt',string(datetime('now',TimeZone='Asia/Shanghai', ...
        Format="yyyy-MM-dd'T'HH:mm:ssXXX")));
validateSuspensionKinematicsProfile(profile);
end
