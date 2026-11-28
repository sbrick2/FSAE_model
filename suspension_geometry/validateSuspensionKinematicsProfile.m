function validateSuspensionKinematicsProfile(profile)
%VALIDATESUSPENSIONKINEMATICSPROFILE Validate data before saving/model import.
arguments
    profile (1,1) struct
end
required={'SchemaVersion','Enabled','WheelOrder','RuntimeTable','LengthUnit','AngleUnit','Source', ...
    'ValidTravel_m','MirroredCorners','AxisFromInitialAngles'};
assert(all(isfield(profile,required)),'SuspensionGeometry:ProfileFormat','曲线包缺少必需字段。');
assert(string(profile.SchemaVersion)=="1.0",'SuspensionGeometry:ProfileVersion','不支持的曲线包版本。');
assert(string(profile.LengthUnit)=="m" && string(profile.AngleUnit)=="rad", ...
    'SuspensionGeometry:ProfileUnits','整车曲线包必须使用 m 和 rad。');
assert(isequal(string(profile.WheelOrder(:)),["FL";"FR";"RL";"RR"]), ...
    'SuspensionGeometry:WheelOrder','曲线包轮序必须为 FL、FR、RL、RR。');
validateattributes(profile.Enabled,{'logical'},{'scalar'});
validateattributes(profile.AxisFromInitialAngles,{'logical'},{'numel',4});
assert(all(ismember(string(profile.MirroredCorners),["FL";"FR";"RL";"RR"])), ...
    'SuspensionGeometry:ProfileMirror','镜像来源记录无效。');
tableData=profile.RuntimeTable;
validateattributes(tableData,{'double'},{'2d','real','finite','ncols',10});
assert(size(tableData,1)>=3 && all(diff(tableData(:,1))>0), ...
    'SuspensionGeometry:ProfileBreakpoints','曲线至少三个点，轮跳必须严格递增。');
assert(tableData(1,1)<=0 && tableData(end,1)>=0 && any(tableData(:,1)==0), ...
    'SuspensionGeometry:ProfileRideHeight','曲线必须包含静态轮跳 0。');
assert(all(tableData(:,10)==1),'SuspensionGeometry:ProfileEnableColumn','曲线包启用列格式错误。');
assert(all(abs(tableData(:,2:9))<pi/2,'all'), ...
    'SuspensionGeometry:ProfileAngles','外倾和转角必须处于 ±90° 内。');
assert(isequal(profile.ValidTravel_m,tableData([1 end],1)'), ...
    'SuspensionGeometry:ProfileRange','有效行程记录与查表端点不一致。');
if isfield(profile,'Ackermann') && ~isempty(profile.Ackermann)
    steeringTable=createSuspensionAckermannTable(profile.Ackermann);
    if isfield(profile.Ackermann,'RuntimeTable')
        assert(isequal(profile.Ackermann.RuntimeTable,steeringTable), ...
            'SuspensionGeometry:AckermannTable','阿克曼查表数据与当前计算曲线不一致。');
    end
end
end
