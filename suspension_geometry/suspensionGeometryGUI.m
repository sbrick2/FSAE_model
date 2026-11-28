function app = suspensionGeometryGUI(filename, options)
%SUSPENSIONGEOMETRYGUI 独立双横臂 / 转向横拉杆硬点分析界面。
%   suspensionGeometryGUI() loads example_hardpoints.csv beside this file.
%   app = suspensionGeometryGUI(filename) reads CSV, Excel or MAT hardpoints.
%   No project initialization, Simulink or optional toolbox is required.
arguments
    filename (1,1) string = ""
    options.Visible (1,1) string {mustBeMember(options.Visible,["on","off"])} = "on"
    options.Parent = []
    options.OnVehicleImport = []
    options.CanImport = []
end
folder = string(fileparts(mfilename('fullpath')));
schema = suspensionGeometrySchema();
if filename==""
    filename = fullfile(folder,"example_hardpoints.csv");
end
data = readSuspensionHardpoints(filename);
data.IsExample = endsWith(filename,"example_hardpoints.csv");
cornerIndex = 1;
result = [];
ackermann = [];
ackermannSnapshot = [];
ackManualDimensions = false;
baseline = [];
baselineCorner = "";
dirty = true;
selectedPoint = [];
visibleRows = (1:10)';
staticCamber = zeros(numel(data.Corners),1);
staticToe = staticCamber;
wheelDimensions = suspensionWheelDimensions();
radii = initialRadii(data,wheelDimensions.TireDiameter_mm/2);

standalone = isempty(options.Parent);
if standalone
    fig = uifigure(Name="Suspension Geometry · 悬架硬点分析", ...
        Position=[50 60 1500 880],Visible="off");
    parent = fig;
else
    parent = options.Parent;
    fig = ancestor(parent,'figure');
end
root = uigridlayout(parent,[4 3]);
root.ColumnWidth = {245,'0.9x','1.4x'};
root.RowHeight = {'fit','1x','1.1x','fit'};
header = uigridlayout(root,[3 2]);
header.Layout.Row = 1; header.Layout.Column = [1 3];
header.ColumnWidth = {'fit','1x'}; header.Padding = [0 0 0 0];
header.RowHeight = {'fit',32,'fit'};
uilabel(header,Text="悬架几何与轮跳分析",FontSize=20,FontWeight="bold");
sourceLabel = uilabel(header,Text="",HorizontalAlignment="right",WordWrap="on");
integrationBar = uigridlayout(header,[1 5]);
place(integrationBar,2,[1 2]);
integrationBar.Padding = [0 0 0 0];
integrationBar.ColumnWidth = {'1x',220,175,200,190};
uilabel(integrationBar,Text="整车接口 · 10DOF 动态轮跳 / 7DOF 静态角度");
wheelBar = uigridlayout(header,[1 4]);
place(wheelBar,3,[1 2]);
wheelBar.Padding = [0 0 0 0]; wheelBar.ColumnWidth = {160,170,160,'1x'};
wheelBar.RowHeight = {'fit'};
wheelVisibleControl = uicheckbox(wheelBar,Text="显示轮胎 / 轮辋",Value=true, ...
    ValueChangedFcn=@changeWheelVisibility);
mountPlaneVisibleControl = uicheckbox(wheelBar,Text="显示轮辋安装面",Value=true, ...
    ValueChangedFcn=@changeMountPlaneVisibility);
axisVisibleControl = uicheckbox(wheelBar,Text="显示轮轴辅助点",Value=false, ...
    ValueChangedFcn=@changeAxisVisibility);
axisVisibleControl.Tooltip = '辅助点定义轮轴方向；隐藏点和辅助轴线不影响运动学计算。';
wheelInfo = uilabel(wheelBar,Text="",WordWrap="on");
wheelInfo.Tooltip = ['按名义尺寸绘制半透明外形。WheelCenter 为轮胎 / 轮辋中心；' ...
    '正 ET 安装面位于中心外侧，硬点坐标保持原始定义。'];

side = uipanel(root,Title="导入与计算");
side.Layout.Row = [2 3]; side.Layout.Column = 1;
controls = uigridlayout(side,[19 2]);
controls.ColumnWidth = {'1x','1x'};
controls.RowHeight = [repmat({'fit'},1,14),{58},repmat({'fit'},1,4)];
controls.Scrollable = "on";
importButton = uibutton(controls,Text="读取硬点文件",ButtonPushedFcn=@importFile);
place(importButton,1,[1 2]);
unitControl = uidropdown(controls,Items={'mm','m'},Value='mm');
place(uilabel(controls,Text="导入单位"),2,1); place(unitControl,2,2);
conventionControl = uidropdown(controls,Items={ ...
    '自动（CAD: X后 / Y右）','项目：X前 / Y左','CAD：X后 / Y右','X后 / Y左'}, ...
    ItemsData={'auto','project','cad','x-rear-y-left'},Value='auto');
place(conventionControl,3,[1 2]);
conventionControl.Tooltip = '单位和坐标选项用于下一次读取；界面坐标始终 X前 / Y左 / Z上，单位 mm。';
cornerControl = uidropdown(controls,Items=cellstr(data.Corners), ...
    Value=char(data.Corners(1)),ValueChangedFcn=@changeCorner);
place(uilabel(controls,Text="悬架 / 车轮"),4,1); place(cornerControl,4,2);
place(uilabel(controls,Text="前视 / 侧视 / 三维同时显示"),5,[1 2]);
radiusControl = uieditfield(controls,'numeric',Value=radii(1), ...
    Limits=[wheelDimensions.RimDiameter_mm/2+1 1000],ValueChangedFcn=@changeSettings);
place(uilabel(controls,Text="轮胎半径 mm"),6,1); place(radiusControl,6,2);
radiusControl.Tooltip = '16×7.5-10 名义外径 406.4 mm，默认半径 203.2 mm；可按实际半径修改。';
camberControl = uieditfield(controls,'numeric',Value=0,Limits=[-45 45], ...
    ValueChangedFcn=@changeSettings);
place(uilabel(controls,Text="初始外倾 °"),7,1); place(camberControl,7,2);
toeControl = uieditfield(controls,'numeric',Value=0,Limits=[-45 45], ...
    ValueChangedFcn=@changeSettings);
place(uilabel(controls,Text="初始前束 °"),8,1); place(toeControl,8,2);
axisLabel = uilabel(controls,Text="",WordWrap="on"); place(axisLabel,9,[1 2]);
rangeGrid = uigridlayout(controls,[2 2]);
rangeGrid.RowHeight = {'fit','fit'}; rangeGrid.Padding = [0 0 0 0];
place(rangeGrid,10,[1 2]);
place(uilabel(rangeGrid,Text="轮跳范围 / mm（回弹 → 压缩）"),1,[1 2]);
minimumControl = uieditfield(rangeGrid,'numeric',Value=-30,Limits=[-500 0], ...
    ValueChangedFcn=@changeSettings);
maximumControl = uieditfield(rangeGrid,'numeric',Value=30,Limits=[0 500], ...
    ValueChangedFcn=@changeSettings);
place(minimumControl,2,1); place(maximumControl,2,2);
minimumControl.Tooltip = '轮跳下限 mm（负：回弹）';
maximumControl.Tooltip = '轮跳上限 mm（正：压缩）';
sampleControl = uieditfield(controls,'numeric',Value=51,Limits=[11 201], ...
    RoundFractionalValues="on",ValueChangedFcn=@changeSettings);
place(uilabel(controls,Text="轮跳采样点数"),11,1); place(sampleControl,11,2);
autoControl = uicheckbox(controls,Text="编辑后自动计算",Value=false, ...
    ValueChangedFcn=@autoChanged); place(autoControl,12,[1 2]);
computeButton = uibutton(controls,Text="更新运动学曲线",ButtonPushedFcn=@recompute);
place(computeButton,13,[1 2]);
travelLabel = uilabel(controls,Text="轮跳预览：0.0 mm"); place(travelLabel,14,[1 2]);
travelControl = uislider(controls,Limits=[-30 30],Value=0, ...
    MajorTicks=[-30 -15 0 15 30],MajorTickLabels={'-30','-15','0','15','30'}, ...
    ValueChangedFcn=@previewTravel); place(travelControl,15,[1 2]);
baselineButton = uibutton(controls,Text="设为对比基准",ButtonPushedFcn=@setBaseline);
clearButton = uibutton(controls,Text="清除基准",ButtonPushedFcn=@clearBaseline);
place(baselineButton,16,1); place(clearButton,16,2);
saveButton = uibutton(controls,Text="保存硬点 CSV",ButtonPushedFcn=@saveHardpoints);
place(saveButton,17,[1 2]);
exportButton = uibutton(controls,Text="导出曲线 / 图表",ButtonPushedFcn=@exportResults);
place(exportButton,18,[1 2]);
exampleButton = uibutton(controls,Text="载入示例数据",ButtonPushedFcn=@loadExample);
place(exampleButton,19,[1 2]);
mirrorControl = uicheckbox(integrationBar,Text="缺失右侧按左右对称镜像",Value=true, ...
    ValueChangedFcn=@invalidateAckermann);
place(mirrorControl,1,2);
mirrorControl.Tooltip = '当导入文件仅包含左侧数据时，勾选后生成 FR / RR，并在曲线包中记录镜像来源。';
profileButton = uibutton(integrationBar,Text="保存四轮整车曲线包",ButtonPushedFcn=@saveProfile);
place(profileButton,1,3);
vehicleButton = uibutton(integrationBar,Text="当前曲线导入整车模型",ButtonPushedFcn=@importCurrentProfile);
place(vehicleButton,1,4);
packageButton = uibutton(integrationBar,Text="读取曲线包并导入整车",ButtonPushedFcn=@importExistingProfile);
place(packageButton,1,5);

geometryGrid = uigridlayout(root,[1 3]);
geometryGrid.Layout.Row = 2; geometryGrid.Layout.Column = [2 3];
geometryGrid.Padding = [0 0 0 0];
frontAxes = uiaxes(geometryGrid); sideAxes = uiaxes(geometryGrid);
threeDAxes = uiaxes(geometryGrid);
geometryAxes = [frontAxes sideAxes threeDAxes];
objects = cell(1,numel(geometryAxes));
for geometryIndex = 1:numel(geometryAxes)
    ax = geometryAxes(geometryIndex);
    place(ax,1,geometryIndex);
    hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    ax.XLabel.String='X / mm'; ax.YLabel.String='Y / mm'; ax.ZLabel.String='Z / mm';
    objects{geometryIndex} = makeGeometryObjects(ax);
end
view(frontAxes,90,0); title(frontAxes,'前视图 · Y-Z');
view(sideAxes,0,0); title(sideAxes,'侧视图 · X-Z');
view(threeDAxes,135,22); title(threeDAxes,'三维悬架视图');
legend(frontAxes,[objects{1}.Links([1 3 5]),objects{1}.Tire,objects{1}.Rim], ...
    {'上叉臂','下叉臂','横拉杆','轮胎外形','轮辋外形'}, ...
    Location='northwest',FontSize=9);

tablePanel = uipanel(root,Title="编辑悬架硬点 · mm · X向前 / Y向左 / Z向上");
tablePanel.Layout.Row = 3; tablePanel.Layout.Column = 2;
tableGrid = uigridlayout(tablePanel,[3 1]);
tableGrid.RowHeight = {'fit','1x','fit'};
groupControl = uidropdown(tableGrid,Items={'全部硬点','上叉臂','下叉臂','转向横拉杆','车轮'}, ...
    ValueChangedFcn=@refreshTable);
pointTable = uitable(tableGrid,ColumnName={'硬点','X','Y','Z'}, ...
    ColumnEditable=[false true true true],ColumnFormat={'char','numeric','numeric','numeric'}, ...
    ColumnWidth={135,90,90,90},RowName={}, ...
    CellEditCallback=@editPoint,CellSelectionCallback=@selectPoint);
pointLabel = uilabel(tableGrid,Text="点击硬点行可在视图中高亮",WordWrap="on");

tabs = uitabgroup(root); tabs.Layout.Row = 3; tabs.Layout.Column = 3;
curveNames = {'Camber_deg','ToeIn_deg','Caster_deg','KPI_deg', ...
    'LateralDisplacement_mm','ScrubRadius_mm','MechanicalTrail_mm'};
curveTitles = {'外倾角','前束角（正：前束内收）','主销后倾角','主销内倾角', ...
    '轮心横向位移（正：向外）','动态主销偏距','机械拖距'};
curveAxes = gobjects(1,7);
currentLines = gobjects(1,7); baseLines = gobjects(1,7); markers = gobjects(1,7);
angleTab = uitab(tabs,Title="角度曲线");
positionTab = uitab(tabs,Title="位移与主销偏距");
ackermannTab = uitab(tabs,Title="阿克曼");
angleGrid = uigridlayout(angleTab,[2 2]);
positionGrid = uigridlayout(positionTab,[2 2]);
for chartIndex = 1:7
    parent = angleGrid;
    localIndex = chartIndex;
    if chartIndex>4, parent = positionGrid; localIndex = chartIndex-4; end
    ax = uiaxes(parent); curveAxes(chartIndex) = ax;
    place(ax,ceil(localIndex/2),1+mod(localIndex-1,2));
    grid(ax,'on'); hold(ax,'on'); title(ax,curveTitles{chartIndex});
    xlabel(ax,'轮心垂向位移 / mm');
    if chartIndex<=4, ylabel(ax,'角度 / °'); else, ylabel(ax,'位移 / mm'); end
    currentLines(chartIndex) = plot(ax,nan,nan,LineWidth=1.6,DisplayName='当前');
    baseLines(chartIndex) = plot(ax,nan,nan,'--',LineWidth=1.3,DisplayName='基准',Visible='off');
    markers(chartIndex) = xline(ax,0,':',HandleVisibility='off');
end
helpText = uitextarea(positionGrid,Editable='off',Value={ ...
    '刚性双横臂 + 固定转向横拉杆'; ...
    '外倾正值：轮胎顶部向外'; '前束正值：车轮向内收'; ...
    '轮跳正值：轮心向上'; '未求解的采样点保留为 NaN'; ...
    '轮轴方向与轮胎半径影响偏距 / 拖距'});
helpText.Layout.Row = 2; helpText.Layout.Column = 2;

ackRoot = uigridlayout(ackermannTab,[3 1],RowHeight={'fit','1x','fit'});
ackControls = uigridlayout(ackRoot,[2 8]);
ackControls.Padding = [0 0 0 0];
ackControls.ColumnWidth = {'fit','1x','fit','1x','fit','1x','1.3x','1.7x'};
ackControls.RowHeight = {26,28};
place(uilabel(ackControls,Text='齿条下限 mm'),1,1);
ackMinimum = uieditfield(ackControls,'numeric',Value=-40,Limits=[-1000 0], ...
    ValueChangedFcn=@invalidateAckermann); place(ackMinimum,1,2);
place(uilabel(ackControls,Text='齿条上限 mm'),1,3);
ackMaximum = uieditfield(ackControls,'numeric',Value=40,Limits=[0 1000], ...
    ValueChangedFcn=@invalidateAckermann); place(ackMaximum,1,4);
ackMinimum.Tooltip = '默认齿条行程 ±40 mm，可按实际行程修改。';
ackMaximum.Tooltip = ackMinimum.Tooltip;
place(uilabel(ackControls,Text='点数'),1,5);
ackSamples = uieditfield(ackControls,'numeric',Value=41,Limits=[11 201], ...
    RoundFractionalValues='on',ValueChangedFcn=@invalidateAckermann); place(ackSamples,1,6);
directionGrid = uigridlayout(ackControls,[1 4],ColumnWidth={'fit','1x','1x','1x'});
place(directionGrid,1,[7 8]); directionGrid.Padding = [0 0 0 0];
uilabel(directionGrid,Text='方向 XYZ');
ackDirection = gobjects(1,3);
for directionIndex=1:3
    initialDirection = double(directionIndex==2);
    ackDirection(directionIndex) = uieditfield(directionGrid,'numeric',Value=initialDirection, ...
        ValueChangedFcn=@invalidateAckermann);
    ackDirection(directionIndex).Tooltip = '齿条移动方向向量，项目 X前 / Y左 / Z上；自动归一化。';
end
ackDimensions = initialAckermannDimensions(data);
place(uilabel(ackControls,Text='轴距 mm'),2,1);
ackWheelbase = uieditfield(ackControls,'numeric',Value=ackDimensions(1),Limits=[0 Inf], ...
    ValueChangedFcn=@ackDimensionChanged); place(ackWheelbase,2,2);
place(uilabel(ackControls,Text='前轮距 mm'),2,3);
ackTrack = uieditfield(ackControls,'numeric',Value=ackDimensions(2),Limits=[0 Inf], ...
    ValueChangedFcn=@ackDimensionChanged); place(ackTrack,2,4);
ackWheelbase.Tooltip = '默认由前后轮心 X 推算；只有前悬数据时必须填写轴距。';
ackTrack.Tooltip = '默认由前轮心 Y 推算；单侧数据的默认值需配合显式左右镜像。';
ackComputeButton = uibutton(ackControls,Text='计算阿克曼',ButtonPushedFcn=@computeAckermann);
place(ackComputeButton,2,[5 6]);
ackExportButton = uibutton(ackControls,Text='导出阿克曼曲线 / 图表', ...
    Enable='off',ButtonPushedFcn=@exportAckermann); place(ackExportButton,2,[7 8]);
ackCharts = uigridlayout(ackRoot,[2 2],Padding=[0 0 0 0]);
ackAxes = gobjects(1,4); ackLines = cell(1,4);
ackTitles = {'左右前轮转向增量','内外轮关系','几何阿克曼率','相对理想转角偏差'};
ackNames = {{'FL','FR','理想 FL','理想 FR'},{'实际','理想阿克曼'}, ...
    {'实际'},{'FL','FR'}};
for chartIndex=1:4
    ax = uiaxes(ackCharts); ackAxes(chartIndex)=ax;
    place(ax,ceil(chartIndex/2),1+mod(chartIndex-1,2));
    hold(ax,'on'); grid(ax,'on'); title(ax,ackTitles{chartIndex});
    if chartIndex==2
        xlabel(ax,'内轮转向增量 / °'); ylabel(ax,'外轮转向增量 / °');
    else
        xlabel(ax,'齿条位移 / mm');
        if chartIndex==3, ylabel(ax,'阿克曼率 / %'); else, ylabel(ax,'转角 / °'); end
    end
    lines = gobjects(1,numel(ackNames{chartIndex}));
    for lineIndex=1:numel(lines)
        style='-';
        if (chartIndex==1 && lineIndex>2) || (chartIndex==2 && lineIndex==2), style='--'; end
        lines(lineIndex)=plot(ax,nan,nan,style,LineWidth=1.4, ...
            DisplayName=ackNames{chartIndex}{lineIndex});
    end
    ackLines{chartIndex}=lines;
    if chartIndex~=3, legend(ax,lines,Location='best',FontSize=8); end
end
yline(ackAxes(3),100,'--','100%',HandleVisibility='off');
yline(ackAxes(3),0,':',HandleVisibility='off');
ackStatus = uilabel(ackRoot,Text='静态轮跳 0；确认镜像、齿条方向与行程后计算，默认行程只是示例。', ...
    WordWrap='on');
statusLabel = uilabel(root,Text="",WordWrap="on");
statusLabel.Layout.Row = 4; statusLabel.Layout.Column = [1 3];

app = struct('Figure',fig,'HardpointTable',pointTable,'GeometryAxes',geometryAxes, ...
    'CurveAxes',curveAxes,'Tabs',tabs,'Recompute',@recompute, ...
    'ExportTo',@exportTo,'BuildProfile',@buildProfile,'SaveProfileTo',@saveProfileTo, ...
    'ImportToModel',@importToModel,'StateHost',root,'GetState',@()root.UserData, ...
    'AckermannTab',ackermannTab,'AckermannAxes',ackAxes, ...
    'CalculateAckermann',@computeAckermann,'ExportAckermannTo',@exportAckermannTo, ...
    'WheelDimensions',wheelDimensions, ...
    'Controls',struct('Corner',cornerControl,'Group',groupControl, ...
    'Unit',unitControl,'Convention',conventionControl, ...
    'Radius',radiusControl,'Camber',camberControl,'Toe',toeControl, ...
    'Minimum',minimumControl,'Maximum',maximumControl,'Samples',sampleControl, ...
    'AutoUpdate',autoControl,'Travel',travelControl,'Compute',computeButton, ...
    'SetBaseline',baselineButton,'ClearBaseline',clearButton,'Mirror',mirrorControl, ...
    'SaveProfile',profileButton,'ImportVehicle',vehicleButton,'WheelVisible',wheelVisibleControl, ...
    'MountPlaneVisible',mountPlaneVisibleControl,'AxisVisible',axisVisibleControl, ...
    'AckMinimum',ackMinimum,'AckMaximum',ackMaximum,'AckSamples',ackSamples, ...
    'RackDirection',ackDirection,'AckWheelbase',ackWheelbase,'AckTrack',ackTrack, ...
    'AckCompute',ackComputeButton,'AckExport',ackExportButton));
if standalone, fig.Visible = options.Visible; end
drawnow;
refreshCornerControls(); refreshTable(); recompute();

    function publish()
        root.UserData = struct('Data',data,'Result',result,'Baseline',baseline, ...
            'Corner',data.Corners(cornerIndex),'Dirty',dirty, ...
            'StaticCamber_deg',staticCamber,'StaticToe_deg',staticToe,'Radii_mm',radii, ...
            'WheelDimensions',wheelDimensions,'Ackermann',ackermann);
        if standalone, fig.UserData = root.UserData; end
    end

    function updateSource()
        [~,name,ext] = fileparts(data.Source);
        prefix = "";
        if data.IsExample, prefix = "示例数据 · "; end
        sourceLabel.Text = prefix+name+ext+" · "+data.Corners(cornerIndex)+ ...
            " · 输入 "+data.InputUnit+" / "+data.Convention;
        sourceLabel.Tooltip = data.Source;
        wheelInfo.Text = sprintf(['轮胎 16×7.5-10：Ø%.1f × 宽 %.1f mm · ' ...
            '轮辋 10×7J：Ø%.1f × 宽 %.1f mm · ET %+.1f mm · 名义外形'], ...
            2*radii(cornerIndex),wheelDimensions.TireWidth_mm, ...
            wheelDimensions.RimDiameter_mm,wheelDimensions.RimWidth_mm,wheelDimensions.ET_mm);
    end

    function refreshCornerControls()
        radiusControl.Value = radii(cornerIndex);
        camberControl.Value = staticCamber(cornerIndex);
        toeControl.Value = staticToe(cornerIndex);
        provided = data.AxisProvided(cornerIndex);
        camberControl.Enable = matlab.lang.OnOffSwitchState(~provided);
        toeControl.Enable = matlab.lang.OnOffSwitchState(~provided);
        if provided
            axisLabel.Text = '轮轴方向由 WheelAxisPoint 硬点定义';
        else
            axisLabel.Text = '原表无轮轴：用初始外倾 / 前束定义，默认 0°';
        end
        applyInitialAngles(); updateSource();
    end

    function applyInitialAngles()
        if data.AxisProvided(cornerIndex), return; end
        xyz = data.Points{cornerIndex}{:,{'X','Y','Z'}};
        sideSign = sign(xyz(9,2));
        camber = staticCamber(cornerIndex); toe = staticToe(cornerIndex);
        normal = [cosd(camber)*sind(toe),sideSign*cosd(camber)*cosd(toe),-sind(camber)];
        xyz(10,:) = xyz(9,:)+100*normal;
        data.Points{cornerIndex}{:,{'X','Y','Z'}} = xyz;
    end

    function refreshTable(varargin)
        switch groupControl.Value
            case '上叉臂', visibleRows = (1:3)';
            case '下叉臂', visibleRows = (4:6)';
            case '转向横拉杆', visibleRows = (7:8)';
            case '车轮', visibleRows = (9:10)';
            otherwise, visibleRows = (1:10)';
        end
        xyz = data.Points{cornerIndex}{visibleRows,{'X','Y','Z'}};
        pointTable.Data = [cellstr(schema.Labels(visibleRows)),num2cell(xyz)];
        publish();
    end

    function markDirty()
        dirty = true; result = [];
        for k = 1:7
            set(currentLines(k),'XData',nan,'YData',nan);
        end
        travelControl.Enable = 'off'; exportButton.Enable = 'off'; baselineButton.Enable = 'off';
        showGeometry(data.Points{cornerIndex}{:,{'X','Y','Z'}},true);
        travelLabel.Text = '轮跳预览：静态（曲线待更新）';
        statusLabel.Text = '硬点 / 参数已修改，请更新曲线。'; publish();
    end

    function editPoint(~,event)
        row = visibleRows(event.Indices(1)); column = event.Indices(2);
        value = event.NewData;
        if ~isnumeric(value) || ~isscalar(value) || ~isreal(value) || ~isfinite(value)
            refreshTable(); showError('坐标必须为有限实数。'); return
        end
        previous = data.Points{cornerIndex};
        data.Points{cornerIndex}{row,column} = value;
        if row==9 && sign(value)~=sign(previous{9,column}) && column==3
            data.Points{cornerIndex} = previous;
            refreshTable(); showError('轮心 Y 必须保持在当前车轮对应的一侧。'); return
        end
        if row==10
            data.AxisProvided(cornerIndex) = true;
        end
        refreshCornerControls(); refreshTable(); markDirty(); invalidateAckermann();
        if row==9 && ~ackManualDimensions, refreshAckermannDimensions(); end
        if autoControl.Value, recompute(); end
    end

    function selectPoint(~,event)
        if isempty(event.Indices), selectedPoint = [];
        else, selectedPoint = visibleRows(event.Indices(1,1)); end
        if ~isempty(selectedPoint)
            pointLabel.Text = schema.Names(selectedPoint)+" · "+schema.Labels(selectedPoint);
        end
        previewTravel();
    end

    function changeSettings(varargin)
        radii(cornerIndex) = radiusControl.Value;
        staticCamber(cornerIndex) = camberControl.Value;
        staticToe(cornerIndex) = toeControl.Value;
        applyInitialAngles(); updateSource(); refreshTable(); markDirty(); invalidateAckermann();
        if autoControl.Value, recompute(); end
    end

    function autoChanged(varargin)
        if autoControl.Value && dirty, recompute(); end
    end

    function changeCorner(varargin)
        cornerIndex = find(data.Corners==string(cornerControl.Value),1);
        selectedPoint = []; pointLabel.Text = '点击硬点行可在视图中高亮';
        refreshCornerControls(); refreshTable(); markDirty(); recompute();
    end

    function changeWheelVisibility(varargin)
        show = matlab.lang.OnOffSwitchState(wheelVisibleControl.Value);
        for j = 1:numel(objects)
            graphics = objects{j};
            set([graphics.Tire graphics.Rim graphics.RimEdges graphics.Wheel],'Visible',show);
        end
        drawnow limitrate
    end

    function changeMountPlaneVisibility(varargin)
        show = matlab.lang.OnOffSwitchState(mountPlaneVisibleControl.Value);
        for j = 1:numel(objects), objects{j}.MountPlane.Visible = show; end
        drawnow limitrate
    end

    function changeAxisVisibility(varargin)
        if ~axisVisibleControl.Value
            for j = 1:numel(objects)
                delete(findall(objects{j}.Points,'Type','datatip'));
            end
        end
        previewTravel(true);
    end

    function recompute(varargin)
        computeButton.Enable = 'off';
        finish = onCleanup(@() restoreControlEnable(computeButton));
        try
            lower = minimumControl.Value; upper = maximumControl.Value;
            if lower>=upper
                error("SuspensionGeometry:Travel", "轮跳下限必须小于上限。");
            end
            travel = unique([linspace(lower,upper,sampleControl.Value)';0]);
            applyInitialAngles();
            solved = solveSuspensionKinematics(data.Points{cornerIndex},travel,radii(cornerIndex));
            result = solved; dirty = false;
            for k = 1:7
                set(currentLines(k),'XData',travel,'YData',result.Curves.(curveNames{k}));
                xlim(curveAxes(k),[lower upper]);
            end
            refreshBaseline();
            travelControl.Limits = [lower upper]; travelControl.Value = 0;
            travelControl.MajorTicks = linspace(lower,upper,5);
            travelControl.MajorTickLabels = cellstr(compose('%.1f',travelControl.MajorTicks));
            travelControl.Enable = 'on'; exportButton.Enable = 'on'; baselineButton.Enable = 'on';
            refreshTable(); previewTravel(true);
            validCount = nnz(result.Curves.Valid);
            statusLabel.Text = sprintf('%s · %d/%d 点有效 · 最大约束误差 %.3g mm · 正轮跳为压缩', ...
                data.Corners(cornerIndex),validCount,numel(travel), ...
                max(result.Curves.ConstraintError_mm,[],'omitnan'));
            if validCount<numel(travel)
                statusLabel.Text = statusLabel.Text+" · 不可达采样保留 NaN，请缩小行程";
            end
            if data.IsExample, statusLabel.Text = "示例数据 · "+statusLabel.Text; end
            publish();
        catch exception
            markDirty(); statusLabel.Text = "计算失败："+string(exception.message);
            showError(exception.message); publish();
        end
    end

    function previewTravel(varargin)
        resetLimits = nargin==1 && islogical(varargin{1});
        if isempty(result)
            showGeometry(data.Points{cornerIndex}{:,{'X','Y','Z'}},resetLimits); return
        end
        indices = find(result.Curves.Valid);
        [~,nearest] = min(abs(result.Curves.WheelTravel_mm(indices)-travelControl.Value));
        k = indices(nearest);
        travel = result.Curves.WheelTravel_mm(k);
        travelControl.Value = travel;
        showGeometry(result.Poses_mm(:,:,k),resetLimits);
        travelLabel.Text = sprintf('轮跳预览：%.1f mm',travel);
        for j = 1:7, markers(j).Value = travel; end
    end

    function showGeometry(xyz,resetLimits)
        wheel = suspensionWheelGeometry(xyz,radii(cornerIndex),wheelDimensions);
        pointRows = 1:9;
        if axisVisibleControl.Value, pointRows = 1:10; end
        extent = wheel.Extent_mm;
        if resetLimits
            extent = [xyz(pointRows,:);extent];
            if ~isempty(result)
                allPoses = reshape(permute(result.Poses_mm(pointRows,:,:),[1 3 2]),[],3);
                centers = reshape(result.Poses_mm(9,:,:),3,[])';
                envelopeRadius = hypot(radii(cornerIndex),wheelDimensions.TireWidth_mm/2);
                extent = [extent;allPoses;centers-envelopeRadius;centers+envelopeRadius];
            end
        end
        for j = 1:numel(objects)
            graphics = objects{j};
            for link = 1:6
                points = xyz(schema.Links(link,:),:);
                set(graphics.Links(link),'XData',points(:,1),'YData',points(:,2),'ZData',points(:,3));
            end
            set(graphics.Points,'XData',xyz(pointRows,1), ...
                'YData',xyz(pointRows,2),'ZData',xyz(pointRows,3));
            set(graphics.Wheel,'XData',wheel.Outline(:,1),'YData',wheel.Outline(:,2),'ZData',wheel.Outline(:,3));
            setSurface(graphics.Tire,wheel.Tire);
            setSurface(graphics.Rim,wheel.Rim);
            setSurface(graphics.MountPlane,wheel.MountPlane);
            set(graphics.RimEdges,'XData',wheel.RimEdges(:,1), ...
                'YData',wheel.RimEdges(:,2),'ZData',wheel.RimEdges(:,3));
            axle = xyz([9 10],:);
            set(graphics.Axis,'XData',axle(:,1),'YData',axle(:,2),'ZData',axle(:,3), ...
                'Visible',matlab.lang.OnOffSwitchState(axisVisibleControl.Value));
            if isempty(selectedPoint) || (selectedPoint==10 && ~axisVisibleControl.Value)
                set(graphics.Selection,'XData',nan,'YData',nan,'ZData',nan);
            else
                set(graphics.Selection,'XData',xyz(selectedPoint,1), ...
                    'YData',xyz(selectedPoint,2),'ZData',xyz(selectedPoint,3));
            end
            if resetLimits
                for dim = 1:3
                    bounds = [min(extent(:,dim),[],'omitnan'),max(extent(:,dim),[],'omitnan')];
                    padding = max(diff(bounds)*0.12,40);
                    limits = bounds+[-padding padding];
                    switch dim
                        case 1, xlim(geometryAxes(j),limits);
                        case 2, ylim(geometryAxes(j),limits);
                        case 3, zlim(geometryAxes(j),limits);
                    end
                end
            end
        end
        drawnow limitrate
    end

    function refreshBaseline()
        matching = ~isempty(baseline) && baselineCorner==data.Corners(cornerIndex);
        for k = 1:7
            if matching
                set(baseLines(k),'XData',baseline.Curves.WheelTravel_mm, ...
                    'YData',baseline.Curves.(curveNames{k}),'Visible','on');
                legend(curveAxes(k),[currentLines(k),baseLines(k)],'当前','基准',Location='best');
            else
                baseLines(k).Visible = 'off'; legend(curveAxes(k),'off');
            end
        end
    end

    function setBaseline(varargin)
        if dirty || isempty(result), return; end
        baseline = result; baselineCorner = data.Corners(cornerIndex);
        refreshBaseline(); publish(); statusLabel.Text = '当前曲线已设为基准；修改硬点后更新曲线可比较。';
    end

    function clearBaseline(varargin)
        baseline = []; baselineCorner = ""; refreshBaseline(); publish();
    end

    function importFile(varargin)
        [name,parent] = uigetfile({'*.xlsx;*.xls;*.csv;*.mat;*.txt','硬点数据'},'读取硬点文件',folder);
        if isequal(name,0), return; end
        installData(fullfile(parent,name),false);
    end

    function loadExample(varargin)
        installData(fullfile(folder,"example_hardpoints.csv"),true);
    end

    function installData(newFile,isExample)
        try
            if isExample, newData = readSuspensionHardpoints(newFile);
            else, newData = readSuspensionHardpoints(newFile,string(unitControl.Value),string(conventionControl.Value)); end
            newData.IsExample = isExample;
            data = newData; cornerIndex = 1;
            ackManualDimensions = false;
            staticCamber = zeros(numel(data.Corners),1); staticToe = staticCamber;
            radii = initialRadii(data,wheelDimensions.TireDiameter_mm/2); baseline = []; selectedPoint = [];
            cornerControl.Items = cellstr(data.Corners); cornerControl.Value = char(data.Corners(1));
            refreshCornerControls(); refreshTable(); markDirty(); recompute();
            refreshAckermannDimensions(); invalidateAckermann();
        catch exception
            showError(exception.message);
        end
    end

    function saveHardpoints(varargin)
        [name,parent] = uiputfile('*.csv','保存全部硬点（项目坐标，mm）',fullfile(folder,'hardpoints_edited.csv'));
        if isequal(name,0), return; end
        try
            writetable(allPoints(data),fullfile(parent,name));
            statusLabel.Text = "硬点已保存（mm，X前 / Y左 / Z上）："+string(fullfile(parent,name));
        catch exception, showError(exception.message);
        end
    end

    function refreshAckermannDimensions()
        dimensions = initialAckermannDimensions(data);
        ackWheelbase.Value = dimensions(1); ackTrack.Value = dimensions(2);
    end

    function ackDimensionChanged(varargin)
        ackManualDimensions = true; invalidateAckermann();
    end

    function snapshot = ackInputs()
        snapshot = struct('Points',{data.Points},'Corners',data.Corners, ...
            'AxisProvided',data.AxisProvided,'Source',data.Source, ...
            'MirrorMissingCorners',mirrorControl.Value,'Radius_mm',radii, ...
            'InitialCamber_deg',staticCamber,'InitialToe_deg',staticToe, ...
            'RackDirection',[ackDirection.Value], ...
            'Wheelbase_mm',ackWheelbase.Value,'TrackFront_mm',ackTrack.Value, ...
            'Minimum_mm',ackMinimum.Value,'Maximum_mm',ackMaximum.Value,'Samples',ackSamples.Value);
    end

    function current = isAckermannCurrent()
        current = ~isempty(ackermann) && isequaln(ackermannSnapshot,ackInputs());
    end

    function invalidateAckermann(varargin)
        ackermann = []; ackermannSnapshot = [];
        for chart=1:4
            for line=1:numel(ackLines{chart})
                set(ackLines{chart}(line),'XData',nan,'YData',nan);
            end
        end
        ackExportButton.Enable = 'off';
        ackStatus.Text = '静态轮跳 0；确认镜像、齿条方向与行程后计算，默认行程只是示例。';
        publish();
    end

    function output = computeAckermann(varargin)
        ackComputeButton.Enable = 'off';
        finish = onCleanup(@() restoreControlEnable(ackComputeButton));
        try
            if ackMinimum.Value>=ackMaximum.Value
                error('SuspensionGeometry:RackRange','齿条下限必须小于上限。');
            end
            applyInitialAngles();
            rack = linspace(ackMinimum.Value,ackMaximum.Value,ackSamples.Value)';
            output = calculateSuspensionAckermann(data,rack, ...
                MirrorMissingCorners=mirrorControl.Value,RackDirection=[ackDirection.Value], ...
                Wheelbase_mm=ackWheelbase.Value,TrackFront_mm=ackTrack.Value,Radius_mm=radii, ...
                InitialCamber_deg=staticCamber,InitialToe_deg=staticToe);
            ackermann = output; ackermannSnapshot = ackInputs();
            curves = output.Curves;
            values = {[curves.SteerFL_deg curves.SteerFR_deg curves.IdealFL_deg curves.IdealFR_deg], ...
                [curves.OuterSteer_deg curves.IdealOuterFromInner_deg],curves.AckermannPercent, ...
                [curves.ErrorFL_deg curves.ErrorFR_deg]};
            for chart=1:4
                x = curves.RackDisplacement_mm;
                if chart==2, x = curves.InnerSteer_deg;
                else, xlim(ackAxes(chart),[ackMinimum.Value ackMaximum.Value]); end
                for line=1:numel(ackLines{chart})
                    set(ackLines{chart}(line),'XData',x,'YData',values{chart}(:,line));
                end
            end
            text = sprintf('轮跳 0 · 扣除静态前束 · %d/%d 点有效', ...
                nnz(curves.Valid),height(curves));
            if any(curves.RateValid)
                rates = curves.AckermannPercent(curves.RateValid);
                text = sprintf('%s · 几何阿克曼 %.1f～%.1f%% · 参考拟合系数 %.3f（系数限幅 %.3f）· RMS %.3f° · 导入整车使用左右轮曲线', ...
                    text,min(rates),max(rates),output.ModelFit.RateUnclamped, ...
                    output.ModelFit.Rate,output.ModelFit.RMS_deg);
            end
            ackStatus.Text = text; ackExportButton.Enable = 'on';
            publish(); drawnow limitrate
        catch exception
            output = []; invalidateAckermann(); ackStatus.Text = "计算失败："+string(exception.message);
            showError(exception.message);
        end
    end

    function exportAckermann(varargin)
        destination = uigetdir(folder,'导出阿克曼 CSV、MAT 和图表');
        if isequal(destination,0), return; end
        try
            exportAckermannTo(string(destination));
        catch exception
            showError(exception.message);
        end
    end

    function exportAckermannTo(destination)
        if ~isAckermannCurrent()
            error('SuspensionGeometry:StaleAckermann','请先按当前参数计算阿克曼曲线后再导出。');
        end
        if ~isfolder(destination), mkdir(destination); end
        originalVisible = fig.Visible; originalTab = tabs.SelectedTab;
        fig.Visible = 'on'; tabs.SelectedTab = ackermannTab; drawnow; pause(0.5);
        progress = uiprogressdlg(fig,Title='导出阿克曼',Message='保存曲线数据',Value=0);
        restore = onCleanup(@()finishExport(progress,originalVisible,originalTab));
        prefix = "Ackermann_"+string(datetime('now',Format='yyyyMMdd_HHmmss_SSS'));
        writetable(ackermann.Curves,fullfile(destination,prefix+"_curves.csv"));
        save(fullfile(destination,prefix+"_analysis.mat"),'ackermann','ackermannSnapshot');
        names = ["steering","inner_outer","percentage","ideal_error"];
        for chart=1:4
            progress.Message = '导出：'+string(ackTitles{chart}); progress.Value = (chart-1)/4;
            exportgraphics(ackAxes(chart),fullfile(destination,prefix+"_"+names(chart)+".png"),Resolution=160);
        end
        statusLabel.Text = "阿克曼 CSV、MAT 与 4 张图表已导出到："+string(destination);
    end

    function profile = buildProfile()
        if ~isAckermannCurrent(), computeAckermann(); end
        assert(isAckermannCurrent(),'SuspensionGeometry:AckermannRequired', ...
            '请先完成有效的阿克曼计算，再保存或导入整车曲线。');
        travel = unique([linspace(minimumControl.Value,maximumControl.Value,sampleControl.Value)';0]);
        profile = createSuspensionKinematicsProfile(data,travel, ...
            MirrorMissingCorners=mirrorControl.Value,Radius_mm=radii, ...
            InitialCamber_deg=staticCamber,InitialToe_deg=staticToe);
        profile.WheelDimensions = wheelDimensions;
        profile.WheelDimensions.TireDiameter_mm = 2*profile.Radius_mm;
        profile.Ackermann = ackermann;
        profile.Ackermann.RuntimeTable = createSuspensionAckermannTable(ackermann);
        validateSuspensionKinematicsProfile(profile);
    end

    function profile = saveProfileTo(destination)
        suspensionProfile = buildProfile();
        save(destination,'suspensionProfile');
        profile = suspensionProfile;
        statusLabel.Text = "四轮曲线包已保存："+string(destination)+profileSummary(profile);
    end

    function saveProfile(varargin)
        [name,parentFolder] = uiputfile('*.mat','保存四轮整车曲线包', ...
            fullfile(folder,'suspension_profile.mat'));
        if isequal(name,0), return; end
        try
            saveProfileTo(fullfile(parentFolder,name));
        catch exception
            showError(exception.message);
        end
    end

    function receipt = importToModel(source,dictionaryPath)
        if ~isempty(options.CanImport) && ~options.CanImport()
            error('SuspensionGeometry:SimulationBusy','仿真正在运行，请结束后再导入悬架曲线。');
        end
        if nargin<1, source=buildProfile(); end
        if nargin<2
            dictionaryPath=fullfile(fileparts(folder),'data','VehicleData.sldd');
        end
        receipt = importSuspensionKinematics(source,DictionaryPath=string(dictionaryPath));
        statusLabel.Text = "悬架曲线已导入整车模型"+profileSummary(receipt.Profile);
        if ~isempty(options.OnVehicleImport), options.OnVehicleImport(receipt); end
    end

    function importCurrentProfile(varargin)
        try
            destination=fullfile(folder,'results');
            if ~isfolder(destination), mkdir(destination); end
            file=fullfile(destination,"vehicle_"+string(datetime('now', ...
                Format='yyyyMMdd_HHmmss_SSS'))+"_profile.mat");
            saveProfileTo(file); importToModel(string(file));
        catch exception
            showError(exception.message);
        end
    end

    function importExistingProfile(varargin)
        [name,parentFolder]=uigetfile('*.mat','读取四轮悬架曲线包',folder);
        if isequal(name,0), return; end
        try
            importToModel(string(fullfile(parentFolder,name)));
        catch exception
            showError(exception.message);
        end
    end

    function text = profileSummary(profile)
        text=sprintf(' · 有效轮跳 %.1f～%.1f mm',profile.ValidTravel_m*1000);
        if isfield(profile,'Ackermann') && ~isempty(profile.Ackermann)
            steeringTable=createSuspensionAckermannTable(profile.Ackermann);
            text=string(text)+sprintf(' · 阿克曼转向曲线，齿条 %.1f～%.1f mm', ...
                min(steeringTable(:,4))*1000,max(steeringTable(:,4))*1000);
        end
        if ~isempty(profile.MirroredCorners)
            text=string(text)+" · 镜像 "+join(profile.MirroredCorners,', ');
        end
        if any(profile.AxisFromInitialAngles)
            text=string(text)+" · 轮轴按输入的初始外倾 / 前束定义";
        end
    end

    function exportResults(varargin)
        destination = uigetdir(folder,'选择曲线和图表输出目录');
        if isequal(destination,0), return; end
        try
            exportTo(string(destination));
        catch exception
            showError(exception.message);
        end
    end

    function exportTo(destination)
        if dirty || isempty(result)
            error("SuspensionGeometry:StaleResults", "请先更新曲线后再导出。");
        end
        if ~isfolder(destination), mkdir(destination); end
        originalVisible = fig.Visible; originalTab = tabs.SelectedTab;
        % UI graphics must render on the main thread. Block interaction during
        % capture so every exported chart belongs to the same input snapshot.
        fig.Visible = 'on'; drawnow; pause(0.5);
        progress = uiprogressdlg(fig,Title='导出图表',Message='保存曲线数据',Value=0);
        restore = onCleanup(@()finishExport(progress,originalVisible,originalTab));
        prefix = data.Corners(cornerIndex)+"_"+string(datetime('now',Format='yyyyMMdd_HHmmss_SSS'));
        writetable(result.Curves,fullfile(destination,prefix+"_curves.csv"));
        hardpoints = allPoints(data);
        settings = struct('Corner',data.Corners(cornerIndex),'Source',data.Source, ...
            'InputConvention',data.Convention,'Radius_mm',radii(cornerIndex), ...
            'AxisProvided',data.AxisProvided,'InitialCamber_deg',staticCamber, ...
            'InitialToe_deg',staticToe,'IsExample',data.IsExample,'WheelDimensions',wheelDimensions);
        settings.WheelDimensions.TireDiameter_mm = 2*radii(cornerIndex);
        save(fullfile(destination,prefix+"_analysis.mat"),'result','hardpoints','settings','baseline');
        for k = 1:7
            if k==1 || k==5
                if k==1, tabs.SelectedTab = angleTab; else, tabs.SelectedTab = positionTab; end
                drawnow; pause(0.25);
            end
            progress.Message = "导出："+string(curveTitles{k}); progress.Value = (k-1)/10;
            exportgraphics(curveAxes(k),fullfile(destination,prefix+"_"+curveNames{k}+".png"),Resolution=160);
        end
        viewNames = ["front","side","three_d"];
        for k = 1:numel(geometryAxes)
            progress.Message = '导出悬架视图'; progress.Value = (6+k)/10;
            exportgraphics(geometryAxes(k), ...
                fullfile(destination,prefix+"_"+viewNames(k)+".png"),Resolution=160);
        end
        statusLabel.Text = "曲线 CSV、MAT 与 10 张图表已导出到："+string(destination);
    end

    function finishExport(progress,originalVisible,originalTab)
        if isvalid(progress), close(progress); end
        if isvalid(fig)
            tabs.SelectedTab = originalTab; fig.Visible = originalVisible;
        end
    end

    function showError(message)
        if isgraphics(fig) && strcmp(fig.Visible,'on'), uialert(fig,message,'悬架几何'); end
    end
end

function place(component,row,column)
component.Layout.Row = row; component.Layout.Column = column;
end

function radii = initialRadii(data,radius)
radii = repmat(radius,numel(data.Corners),1);
end

function dimensions = initialAckermannDimensions(data)
frontX = []; frontY = []; rearX = [];
for k=1:numel(data.Corners)
    if startsWith(data.Corners(k),'F')
        frontX(end+1) = data.Points{k}.X(9); %#ok<AGROW>
        frontY(end+1) = data.Points{k}.Y(9); %#ok<AGROW>
    else
        rearX(end+1) = data.Points{k}.X(9); %#ok<AGROW>
    end
end
wheelbase = 0; track = 0;
if ~isempty(frontX) && ~isempty(rearX), wheelbase = max(0,mean(frontX)-mean(rearX)); end
if numel(frontY)==2, track = max(frontY)-min(frontY);
elseif isscalar(frontY), track = 2*abs(frontY); end
dimensions = [wheelbase track];
end

function points = allPoints(data)
blocks = data.Points;
for k = 1:numel(blocks)
    blocks{k}.Corner = repmat(data.Corners(k),height(blocks{k}),1);
end
points = vertcat(blocks{:});
end

function objects = makeGeometryObjects(ax)
palette = colororder(ax);
lines = gobjects(1,6);
for k = 1:6
    color = palette(1,:);
    if k>=3 && k<=4
        color = palette(2,:);
    elseif k==5
        color = palette(3,:);
    elseif k==6
        color = [0.3 0.3 0.3];
    end
    lines(k) = plot3(ax,nan,nan,nan,LineWidth=2.8,Color=color,HandleVisibility='off');
end
points = scatter3(ax,nan,nan,nan,40,'filled',HandleVisibility='off',Tag='SuspensionHardpoints');
wheel = plot3(ax,nan,nan,nan,Color=[0.5 0.5 0.5],LineWidth=2,HandleVisibility='off');
tire = surf(ax,nan(2),nan(2),nan(2),FaceColor=[0.48 0.48 0.48], ...
    FaceAlpha=0.18,EdgeColor='none',HandleVisibility='off',Tag='SuspensionTire', ...
    HitTest='off',PickableParts='none');
rim = surf(ax,nan(2),nan(2),nan(2),FaceColor=[0.65 0.76 0.85], ...
    FaceAlpha=0.30,EdgeColor='none',HandleVisibility='off',Tag='SuspensionRim', ...
    HitTest='off',PickableParts='none');
mountPlane = surf(ax,nan(2),nan(2),nan(2),FaceColor=[0.85 0.6 0.15], ...
    FaceAlpha=0.12,EdgeColor='none',HandleVisibility='off',Tag='SuspensionMountPlane', ...
    HitTest='off',PickableParts='none');
rimEdges = plot3(ax,nan,nan,nan,Color=[0.55 0.7 0.8],LineWidth=1,HandleVisibility='off');
axisLine = plot3(ax,nan,nan,nan,'--',Color=[0.45 0.45 0.45], ...
    HandleVisibility='off',Visible='off',Tag='SuspensionWheelAxis');
selection = scatter3(ax,nan,nan,nan,130,'o',LineWidth=2, ...
    MarkerEdgeColor=[0.85 0.2 0.1],HandleVisibility='off',Tag='SuspensionSelectedPoint');
objects = struct('Links',lines,'Points',points,'Wheel',wheel,'Axis',axisLine,'Selection',selection, ...
    'Tire',tire,'Rim',rim,'MountPlane',mountPlane,'RimEdges',rimEdges);
end

function setSurface(surface,points)
set(surface,'XData',points(:,:,1),'YData',points(:,:,2),'ZData',points(:,:,3));
end

function restoreControlEnable(control)
if ~isempty(control) && isgraphics(control)
    control.Enable = 'on';
end
end
