function data = readSuspensionHardpoints(source, unit, convention)
%READSUSPENSIONHARDPOINTS Read CSV/XLSX/MAT or table; return coordinates in mm.
% Columns: Point,X,Y,Z and optional Corner (FL/FR/RL/RR).
% A MAT file contains a table named hardpoints, or a scalar struct hardpoints
% whose point fields are 1-by-3 vectors (optionally nested under corner fields).
arguments
    source
    unit (1,1) string {mustBeMember(unit,["mm","m"])} = "mm"
    convention (1,1) string {mustBeMember(convention, ...
        ["auto","project","cad","x-rear-y-left"])} = "auto"
end
sourceLabel = "内存硬点数据";
if ischar(source) || (isstring(source) && isscalar(source))
    filename = string(source);
    if ~isfile(filename)
        error("SuspensionGeometry:FileNotFound", "找不到硬点文件：%s", filename);
    end
    [~,~,extension] = fileparts(filename);
    switch lower(extension)
        case {'.csv','.xlsx','.xls','.txt'}
            source = readtable(filename, VariableNamingRule="preserve", TextType="string");
        case '.mat'
            loaded = load(filename, "hardpoints");
            if ~isfield(loaded,"hardpoints")
                error("SuspensionGeometry:MATFormat", "MAT 文件需要包含 hardpoints 表或结构体。");
            end
            source = loaded.hardpoints;
        otherwise
            error("SuspensionGeometry:FileFormat", "请选择 CSV、Excel 或 MAT 文件。");
    end
    sourceLabel = filename;
end
schema = suspensionGeometrySchema();
if isstruct(source) && isscalar(source)
    corners = intersect(["FL","FR","RL","RR"], string(fieldnames(source)), "stable");
    if isempty(corners)
        source = structTable(source, "", schema.Names);
    else
        blocks = cell(numel(corners),1);
        for k = 1:numel(corners)
            blocks{k} = structTable(source.(corners(k)), corners(k), schema.Names);
        end
        source = vertcat(blocks{:});
    end
end
if ~istable(source)
    error("SuspensionGeometry:InputFormat", "硬点数据必须是表或按硬点名称组织的结构体。");
end
variables = string(source.Properties.VariableNames);
isChinese = all(ismember(["悬架","硬点"],variables));
if convention=="auto"
    convention = "project";
    if isChinese, convention = "cad"; end
end
if isChinese
    source = chineseTable(source,unit,convention);
    variables = string(source.Properties.VariableNames);
end
required = ["Point","X","Y","Z"];
for k = 1:numel(required)
    index = find(strcmpi(variables,required(k)));
    if numel(index) ~= 1
        error("SuspensionGeometry:Columns", "硬点表需要唯一的 %s 列。", required(k));
    end
    source.Properties.VariableNames{index} = char(required(k));
end
cornerColumn = find(strcmpi(variables,"Corner"));
if numel(cornerColumn) > 1
    error("SuspensionGeometry:Corner", "Corner 列必须唯一。");
elseif ~isempty(cornerColumn)
    source.Properties.VariableNames{cornerColumn} = 'Corner';
end
point = strtrim(string(source.Point));
if any(ismissing(point) | strlength(point)==0)
    error("SuspensionGeometry:PointName", "Point 列不能包含空名称。");
end
xyz = zeros(height(source),3);
for k = 1:3
    values = source.(required(k+1));
    if ~isnumeric(values)
        values = str2double(string(values));
    end
    if ~isreal(values) || size(values,2) ~= 1 || any(~isfinite(values))
        error("SuspensionGeometry:Coordinates", "%s 列必须是有限实数。", required(k+1));
    end
    xyz(:,k) = double(values);
end
if unit == "m"
    xyz = 1000*xyz;
end
switch convention
    case "cad", xyz(:,1:2) = -xyz(:,1:2);
    case "x-rear-y-left", xyz(:,1) = -xyz(:,1);
end
if ~isempty(cornerColumn)
    corner = upper(strtrim(string(source.Corner)));
    if any(~ismember(corner,["FL","FR","RL","RR"]))
        error("SuspensionGeometry:Corner", "Corner 列只能使用 FL、FR、RL、RR。");
    end
else
    % No corner column: infer axle/side from wheel-center coordinates.
    wc = find(strcmpi(point,"WheelCenter"));
    if numel(wc) ~= 1 || xyz(wc,2)==0
        error("SuspensionGeometry:WheelCenter", "请提供唯一 WheelCenter，且 Y 不能为零。");
    end
    inferred = "FL";
    if xyz(wc,1)<0, inferred = "RL"; end
    if xyz(wc,2)<0, inferred = replace(inferred,"L","R"); end
    corner = repmat(inferred,height(source),1);
end
corners = intersect(["FL","FR","RL","RR"],unique(corner),"stable");
corners = corners(:);
points = cell(numel(corners),1);
axisProvided = false(numel(corners),1);
for k = 1:numel(corners)
    rows = find(corner==corners(k));
    names = point(rows);
    [found,order] = ismember(lower(schema.Names),lower(names));
    if any(~found(1:9))
        error("SuspensionGeometry:MissingPoint", "%s 缺少硬点：%s", corners(k), ...
            strjoin(schema.Names(~found),", "));
    end
    if numel(unique(lower(names)))~=numel(names)
        error("SuspensionGeometry:DuplicatePoint", "%s 存在重复硬点名称。",corners(k));
    end
    if numel(rows)~=9+found(10)
        error("SuspensionGeometry:UnknownPoint", "%s 包含未知硬点，请使用模板点名。",corners(k));
    end
    values = zeros(10,3);
    values(found,:) = xyz(rows(order(found)),:);
    axisProvided(k) = found(10);
    if ~found(10)
        values(10,:) = values(9,:)+[0 sign(values(9,2))*100 0];
    end
    if sign(values(9,2)) ~= (1-2*endsWith(corners(k),"R"))
        error("SuspensionGeometry:CornerSide", "%s 的轮心 Y 与左右侧标记不一致。",corners(k));
    end
    points{k} = table(schema.Names,values(:,1),values(:,2),values(:,3), ...
        VariableNames={'Point','X','Y','Z'});
end
data = struct('Corners',corners,'Points',{points},'Source',sourceLabel,'IsExample',false, ...
    'AxisProvided',axisProvided,'Convention',convention,'InputUnit',unit);
end

function result = chineseTable(source,unit,convention)
% Chinese CAD workbook: 悬架 / 硬点 / X / mm / Y / mm / Z / mm.
variables = string(source.Properties.VariableNames);
xyz = zeros(height(source),3);
for k = 1:3
    names = ["X","Y","Z"];
    match = find(startsWith(upper(strtrim(variables)),names(k)+" ") | ...
        strcmpi(variables,names(k)) | startsWith(upper(variables),names(k)+"/"));
    if numel(match)~=1
        error("SuspensionGeometry:Columns", "中文硬点表缺少唯一的 %s 坐标列。",names(k));
    end
    if contains(lower(variables(match)),"mm") && unit~="mm"
        error("SuspensionGeometry:Units", "原表表头明确为 mm，请选择 mm 导入。");
    end
    values = source.(variables(match));
    if ~isnumeric(values), values = str2double(string(values)); end
    xyz(:,k) = values;
end
rawNames = erase(strtrim(string(source.("硬点")))," ");
aliases = ["上横臂前内点","UpperWishboneFront"; "上横臂后内点","UpperWishboneRear"; ...
    "上球头/UCA外点","UpperWishboneOuter"; "下横臂前内点","LowerWishboneFront"; ...
    "下横臂后内点","LowerWishboneRear"; "下球头/LCA外点","LowerWishboneOuter"; ...
    "转向拉杆内点","TieRodInner"; "束杆内点","TieRodInner"; ...
    "转向拉杆外点","TieRodOuter"; "前束拉杆外点","TieRodOuter"; "轮心","WheelCenter"];
[found,index] = ismember(rawNames,aliases(:,1));
if any(~found)
    error("SuspensionGeometry:PointName", "未识别的中文硬点：%s",strjoin(rawNames(~found),", "));
end
point = aliases(index,2);
axle = strtrim(string(source.("悬架")));
corner = strings(height(source),1);
for name = reshape(unique(axle),1,[])
    rows = find(axle==name);
    wc = rows(point(rows)=="WheelCenter");
    if numel(wc)~=1
        error("SuspensionGeometry:WheelCenter", "%s 需要唯一轮心。",name);
    end
    y = xyz(wc,2);
    if convention=="cad", y = -y; end
    label = "F";
    if contains(name,"后"), label = "R";
    elseif ~contains(name,"前")
        error("SuspensionGeometry:Corner", "悬架列需要使用前悬或后悬。");
    end
    if y>0, label = label+"L"; else, label = label+"R"; end
    corner(rows) = label;
end
result = table(point,xyz(:,1),xyz(:,2),xyz(:,3),corner, ...
    VariableNames={'Point','X','Y','Z','Corner'});
end

function result = structTable(points, corner, names)
xyz = zeros(numel(names),3);
for k = 1:numel(names)
    if ~isfield(points,names(k))
        error("SuspensionGeometry:MissingPoint", "结构体缺少 %s。",names(k));
    end
    value = points.(names(k));
    if ~isnumeric(value) || ~isreal(value) || numel(value)~=3
        error("SuspensionGeometry:Coordinates", "%s 必须是三个数值坐标。",names(k));
    end
    xyz(k,:) = reshape(value,1,3);
end
result = table(names,xyz(:,1),xyz(:,2),xyz(:,3), ...
    VariableNames={'Point','X','Y','Z'});
if corner ~= ""
    result.Corner = repmat(corner,numel(names),1);
end
end
