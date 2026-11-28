classdef FSAETireModelPanel < handle
    %FSAETIREMODELPANEL 嵌入整车 APP 的轮胎特性及模型选择界面。
    properties (SetAccess = private)
        ProfileDropDown
        ModelDropDown
        CurveDropDown
        NormalLoadField
        NormalLoadsField
        CamberField
        RoadGripField
        RoadMuField
        SpeedField
        AutoSmoothCheckBox
        SyncRadiusCheckBox
        ApplyButton
        RefreshButton
        OpenFigureButton
        StatusLabel
        Axes
        ChartTabGroup
        ChartTabs = gobjects(0)
        ChartAxes = gobjects(0)
        InfoTabGroup
        CharacteristicsTable
        DetailsArea
        RelaxationTable
        LastPreview = struct()
        LastCharacteristics = struct()
    end

    properties (Access = private)
        DictionaryPath (1, 1) string
        BeforeApply (1, 1) function_handle = @(model) []
        OnApplied (1, 1) function_handle = @(selection) []
        Profiles = struct([])
        Relaxation = struct()
        Selection = struct()
        ChartKeys (:, 1) string = strings(0, 1)
        ChartRendered (:, 1) logical = false(0, 1)
        IsSyncingChartSelection (1, 1) logical = false
    end

    methods
        function panel = FSAETireModelPanel(parent, options)
            arguments
                parent
                options.DictionaryPath (1, 1) string
                options.BeforeApply (1, 1) function_handle = @(model) []
                options.OnApplied (1, 1) function_handle = @(selection) []
            end
            panel.DictionaryPath = options.DictionaryPath;
            panel.BeforeApply = options.BeforeApply;
            panel.OnApplied = options.OnApplied;
            panel.createComponents(parent);
            panel.runSafely(@() panel.refresh());
        end

        function refresh(panel)
            %REFRESH 重新读取当前字典；读取和预览不会写入轮胎选择。
            dictionary = Simulink.data.dictionary.open(panel.DictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            section = getSection(dictionary, "Design Data");
            database = loadTireDatabase();
            selection = getValue(getEntry(section, "TireSelection"));
            names = string({database.Profiles.Name});
            assert(~isempty(names), "FSAE:TirePanel:NoProfiles", "尚未安装轮胎档案。");
            panel.Profiles = database.Profiles;
            panel.Selection = selection;
            displayItems = formatProfileLabels(database.Profiles);
            panel.ProfileDropDown.ItemsData = {};
            panel.ProfileDropDown.Items = cellstr(displayItems);
            panel.ProfileDropDown.ItemsData = cellstr(names);
            if any(names == string(selection.ProfileName))
                panel.ProfileDropDown.Value = char(selection.ProfileName);
            end
            try
                [modelName, modelMode] = resolveTireModelMode(selection.ModelMode);
                if modelMode >= 1 && modelMode <= 3
                    panel.ModelDropDown.Value = char(modelName);
                end
            catch
                % 保留下拉框当前默认选项。
            end
            if exist(section, "TireRelaxation")
                panel.Relaxation = getValue(getEntry(section, "TireRelaxation"));
                p = panel.Relaxation;
                panel.RelaxationTable.Data = table(p.NormalLoadN(:), ...
                    p.SigmaXM(:), p.SigmaYM(:), ...
                    'VariableNames', {'NormalLoadN', 'SigmaXM', 'SigmaYM'});
            else
                panel.Relaxation = struct();
                panel.RelaxationTable.Data = table();
            end
            panel.updatePreview();
        end

        function setModel(panel, model)
            %SETMODEL 同步时域页选择，不写入字典。
            arguments
                panel
                model (1, 1) string
            end
            if any(model == string(panel.ModelDropDown.ItemsData)) && ...
                    string(panel.ModelDropDown.Value) ~= model
                panel.ModelDropDown.Value = char(model);
                panel.updatePreview();
            end
        end

        function selectChart(panel, chartIdentifier)
            %SELECTCHART 按特性键名或标签标题切换并按需渲染当前图标签页。
            arguments
                panel
                chartIdentifier (1, 1) string
            end
            if isempty(panel.ChartKeys)
                return
            end
            index = find(panel.ChartKeys == chartIdentifier, 1);
            if isempty(index)
                titles = string({panel.LastCharacteristics.ChartSpecs.Title});
                index = find(titles == chartIdentifier, 1);
            end
            assert(~isempty(index), "FSAE:TirePanel:UnknownChart", ...
                "当前模型下不存在特性视图：%s", chartIdentifier);
            panel.IsSyncingChartSelection = true;
            cleanup = onCleanup(@() panel.clearSyncFlag());
            panel.ChartTabGroup.SelectedTab = panel.ChartTabs(index);
            panel.CurveDropDown.Value = char(panel.ChartKeys(index));
            panel.ensureChartRendered(index);
            panel.Axes = panel.ChartAxes(index);
            panel.LastPreview = panel.buildLastPreview(panel.LastCharacteristics, panel.ChartKeys(index));
        end

        function fig = openCharacteristicsFigure(panel, options)
            %OPENCHARACTERISTICSFIGURE 在独立多标签图窗中展开当前轮胎全套特性曲线。
            arguments
                panel
                options.Visible (1, 1) string {mustBeMember(options.Visible, ["on", "off"])} = "on"
            end
            assert(~isempty(fieldnames(panel.LastCharacteristics)), ...
                "FSAE:TirePanel:NoCharacteristics", "当前无可用的轮胎特性结果。");
            result = panel.LastCharacteristics;
            specs = result.ChartSpecs;
            figTitle = sprintf("%s | %s 轮胎特性", result.ProfileName, upper(result.Model));
            fig = figure(Name = figTitle, NumberTitle = "off", ...
                Visible = options.Visible, WindowStyle = "normal", ...
                Position = [120, 80, 1080, 720]);
            tabGroup = uitabgroup(Parent = fig);
            for index = 1:numel(specs)
                tabHandle = uitab(tabGroup, Title = specs(index).Title);
                ax = createCharacteristicTabAxes(tabHandle);
                plotTireCharacteristicChart(ax, result, string(specs(index).Key));
            end
            if ~isempty(panel.ChartKeys)
                activeIndex = panel.activeChartIndex();
                if activeIndex >= 1 && activeIndex <= numel(tabGroup.Children)
                    tabGroup.SelectedTab = tabGroup.Children(activeIndex);
                end
            end
        end

        function updatePreview(panel)
            %UPDATEPREVIEW 提交工况后刷新全部特性计算与当前选中标签页，失败时清除过期数据。
            try
                profile = panel.selectedProfile();
                model = string(panel.ModelDropDown.Value);
                normalLoads = parseNormalLoadsInput(panel.NormalLoadsField.Value);
                if model == "ttc_map"
                    pointCount = 121;
                    gridPointCount = 31;
                else
                    pointCount = 201;
                    gridPointCount = 51;
                end
                result = evaluateTireModelCharacteristics(profile, model, panel.Relaxation, ...
                    NormalLoadN = panel.NormalLoadField.Value, ...
                    NormalLoadsN = normalLoads, ...
                    CamberDeg = panel.CamberField.Value, ...
                    RoadGripScale = panel.RoadGripField.Value, ...
                    RoadMuLimit = panel.RoadMuField.Value, ...
                    TransportSpeedMps = panel.SpeedField.Value, ...
                    PointCount = pointCount, ...
                    CombinedGridPointCount = gridPointCount, ...
                    AutoSmooth = logical(panel.AutoSmoothCheckBox.Value));
                panel.LastCharacteristics = result;
                panel.syncChartTabs(result);
                activeIndex = panel.activeChartIndex();
                panel.ensureChartRendered(activeIndex);
                panel.Axes = panel.ChartAxes(activeIndex);
                panel.LastPreview = panel.buildLastPreview(result, panel.ChartKeys(activeIndex));
                panel.CharacteristicsTable.Data = result.Characteristics;
                panel.StatusLabel.Text = sprintf("预览：%s（%s）\n载荷扫描：%s\n点击“应用到整车仿真”保存轮胎选择。", ...
                    string(profile.Name), model, strjoin(compose("%.0f N", result.NormalLoadsN), " / "));
                panel.updateDetails(profile, result);
            catch exception
                panel.LastPreview = struct();
                panel.LastCharacteristics = struct();
                panel.ChartRendered(:) = false;
                if ~isempty(panel.ChartAxes) && any(isgraphics(panel.ChartAxes))
                    activeIndex = min(max(panel.activeChartIndex(), 1), numel(panel.ChartAxes));
                    ax = panel.ChartAxes(activeIndex);
                    if isgraphics(ax)
                        colorbar(ax, "off");
                        legend(ax, "off");
                        cla(ax, "reset");
                        title(ax, "无可用预览");
                        panel.Axes = ax;
                    end
                end
                panel.CharacteristicsTable.Data = table();
                panel.StatusLabel.Text = string(exception.message);
                if ~isempty(panel.Profiles)
                    panel.updateDetailsFallback(panel.selectedProfile(), exception.message);
                end
            end
        end

        function selection = applySelection(panel)
            %APPLYSELECTION 显式保存模型及档案，随后通知整车 APP。
            model = string(panel.ModelDropDown.Value);
            panel.BeforeApply(model);
            profile = panel.selectedProfile();
            if model == "mf62_relaxation"
                assert(isfield(panel.Relaxation, "SigmaXM"), ...
                    "FSAE:TirePanel:MissingRelaxation", "当前字典未安装松弛参数。");
            end
            [~, modelMode] = resolveTireModelMode(model);
            confirmed = isfield(panel.Selection, "VehicleSelectionConfirmed") && ...
                panel.Selection.VehicleSelectionConfirmed && ...
                string(panel.Selection.ProfileName) == string(profile.Name);
            selection = selectTireProfile(string(profile.Name), double(modelMode), ...
                DictionaryPath = panel.DictionaryPath, ...
                ConfirmVehicleSelection = confirmed, ...
                UpdateVehicleRadius = logical(panel.SyncRadiusCheckBox.Value));
            panel.Selection = selection;
            panel.OnApplied(selection);
            radiusNote = "";
            if isfield(selection, "RadiusSynchronized") && selection.RadiusSynchronized
                radiusNote = sprintf("\n已同步轮胎半径：有效 %.3f m / 自由 %.3f m", ...
                    selection.EffectiveRadiusM, selection.UnloadedRadiusM);
            end
            panel.StatusLabel.Text = "已应用到整车仿真：" + string(profile.Name) + ...
                newline + model + radiusNote + newline + ...
                "GGV 与准静态使用所选轮胎的稳态极限；已有 GGV 文件需重新生成。";
        end
    end

    methods (Access = private)
        function createComponents(panel, parent)
            root = uigridlayout(parent, [1, 2], ColumnWidth = {320, '1x'});
            controls = uigridlayout(root, [15, 2], ...
                ColumnWidth = {112, '1x'}, ...
                RowHeight = {30, 30, 30, 30, 30, 30, 30, 30, 30, 26, 26, 54, 34, 32, '1x'}, ...
                RowSpacing = 6, ...
                Scrollable = 'on');
            labels = ["轮胎档案", "轮胎模型", "特性视图", "基准载荷 / N", ...
                "多载荷列表 / N", "外倾角 / deg", "路面附着缩放", "路面摩擦上限", "输运速度 / m/s"];
            for row = 1:numel(labels)
                label = uilabel(controls, Text = labels(row));
                label.Layout.Row = row;
                label.Layout.Column = 1;
            end
            panel.ProfileDropDown = uidropdown(controls, Items = {'读取中'});
            panel.ModelDropDown = uidropdown(controls, ...
                Items = {'MF62 稳态', 'MF62 松弛', 'TTC 数据映射'}, ...
                ItemsData = {'mf62', 'mf62_relaxation', 'ttc_map'});
            panel.CurveDropDown = uidropdown(controls, ...
                Items = {'纯侧向力'}, ...
                ItemsData = {'pure_lateral'}, ...
                ValueChangedFcn = @(~, ~) panel.onCurveDropDownChanged());
            panel.NormalLoadField = uieditfield(controls, 'numeric', ...
                Limits = [0, Inf], Value = 667, ...
                Tooltip = '用于外倾角、联合滑移、云图与松弛阶跃响应的基准工况载荷。');
            panel.NormalLoadsField = uieditfield(controls, 'text', ...
                Value = '', ...
                Placeholder = '留空默认 50%～150% 基准载荷', ...
                Tooltip = '可选多载荷扫描列表（单位 N，逗号或空格分隔，如 400, 600, 800, 1000）；留空按基准载荷自动生成 5 档。');
            panel.CamberField = uieditfield(controls, 'numeric', ...
                Limits = [-15, 15], Value = 0);
            panel.RoadGripField = uieditfield(controls, 'numeric', ...
                Limits = [0, Inf], Value = 1);
            panel.RoadMuField = uieditfield(controls, 'numeric', ...
                Limits = [0, Inf], Value = Inf, ...
                Tooltip = 'Inf 表示不额外限制；输入 0 表示零附着。');
            panel.SpeedField = uieditfield(controls, 'numeric', Value = 10, ...
                Tooltip = '用于固定工况松弛响应；速度取绝对值并按模型最小速度正则化。');

            valueFields = {panel.ProfileDropDown, panel.ModelDropDown, panel.CurveDropDown, ...
                panel.NormalLoadField, panel.NormalLoadsField, panel.CamberField, ...
                panel.RoadGripField, panel.RoadMuField, panel.SpeedField};
            for row = 1:numel(valueFields)
                valueFields{row}.Layout.Row = row;
                valueFields{row}.Layout.Column = 2;
                if row ~= 3
                    valueFields{row}.ValueChangedFcn = @(~, ~) panel.updatePreview();
                end
            end

            panel.AutoSmoothCheckBox = uicheckbox(controls, ...
                Text = '自动平滑特性曲线 (Savitzky-Golay)', ...
                Value = true, ...
                ValueChangedFcn = @(~, ~) panel.updatePreview());
            panel.AutoSmoothCheckBox.Layout.Row = 10;
            panel.AutoSmoothCheckBox.Layout.Column = [1, 2];

            panel.SyncRadiusCheckBox = uicheckbox(controls, ...
                Text = '应用时同步更新轮胎半径 (自由/有效)', ...
                Value = true, ...
                Tooltip = '勾选后，应用轮胎时自动更新 VehicleData.sldd 中的 Tire.EffectiveRadius、Tire.UnloadedRadius 及控制器半径别名，并刷新“车辆参数”页。');
            panel.SyncRadiusCheckBox.Layout.Row = 11;
            panel.SyncRadiusCheckBox.Layout.Column = [1, 2];

            note = uilabel(controls, WordWrap = 'on', ...
                Text = '工况仅用于此页特性评估与预览。应用操作保存轮胎档案和模型；整车载荷与外倾角仍由车辆模型计算。');
            note.Layout.Row = 12;
            note.Layout.Column = [1, 2];

            panel.ApplyButton = uibutton(controls, Text = '应用到整车仿真', ...
                FontWeight = 'bold', ...
                ButtonPushedFcn = @(~, ~) panel.runSafely(@() panel.applySelection()));
            panel.ApplyButton.Layout.Row = 13;
            panel.ApplyButton.Layout.Column = [1, 2];

            actionButtons = uigridlayout(controls, [1, 2], ...
                ColumnWidth = {'1x', '1x'}, Padding = [0, 0, 0, 0], ColumnSpacing = 6);
            actionButtons.Layout.Row = 14;
            actionButtons.Layout.Column = [1, 2];
            panel.RefreshButton = uibutton(actionButtons, Text = '从字典刷新', ...
                ButtonPushedFcn = @(~, ~) panel.runSafely(@() panel.refresh()));
            panel.OpenFigureButton = uibutton(actionButtons, Text = '打开独立图窗', ...
                ButtonPushedFcn = @(~, ~) panel.runSafely(@() panel.openCharacteristicsFigure()));

            panel.StatusLabel = uilabel(controls, Text = '读取轮胎数据…', ...
                WordWrap = 'on', VerticalAlignment = 'top');
            panel.StatusLabel.Layout.Row = 15;
            panel.StatusLabel.Layout.Column = [1, 2];

            display = uigridlayout(root, [2, 1], RowHeight = {'1x', 230}, RowSpacing = 8);
            panel.ChartTabGroup = uitabgroup(display, ...
                SelectionChangedFcn = @(~, ~) panel.onChartTabChanged());
            panel.ChartTabGroup.Layout.Row = 1;

            % 创建初始占位标签页，保证构造失败时 panel.Axes 仍为有效 uiaxes
            placeholderTab = uitab(panel.ChartTabGroup, Title = '特性预览');
            placeholderGrid = uigridlayout(placeholderTab, [1, 1], Padding = [6, 6, 6, 6]);
            placeholderAxes = uiaxes(placeholderGrid);
            grid(placeholderAxes, 'on');
            panel.ChartTabs = placeholderTab;
            panel.ChartAxes = placeholderAxes;
            panel.Axes = placeholderAxes;

            panel.InfoTabGroup = uitabgroup(display);
            panel.InfoTabGroup.Layout.Row = 2;

            summaryTab = uitab(panel.InfoTabGroup, Title = '特性汇总表');
            summaryGrid = uigridlayout(summaryTab, [1, 1], Padding = [4, 4, 4, 4]);
            panel.CharacteristicsTable = uitable(summaryGrid, ...
                ColumnName = {'载荷 / N', '峰值 |Fx| / N', '峰值 |Fy| / N', ...
                    '峰值 μx', '峰值 μy', '峰值Fx滑移率', '峰值Fy侧偏角 / deg', ...
                    '纵向滑移刚度 / N', '侧偏刚度 / (N/rad)'}, ...
                ColumnWidth = {'auto', 'auto', 'auto', 'auto', 'auto', ...
                    'auto', 'auto', 'auto', '1x'}, ...
                ColumnEditable = false, RowName = {});

            detailsTab = uitab(panel.InfoTabGroup, Title = '模型与数据说明');
            detailsGrid = uigridlayout(detailsTab, [1, 1], Padding = [4, 4, 4, 4]);
            panel.DetailsArea = uitextarea(detailsGrid, Editable = 'off');

            relaxationTab = uitab(panel.InfoTabGroup, Title = '松弛长度参数');
            relaxationGrid = uigridlayout(relaxationTab, [1, 1], Padding = [4, 4, 4, 4]);
            panel.RelaxationTable = uitable(relaxationGrid, ...
                ColumnName = {'载荷 / N', '纵向松弛长度 / m', '侧向松弛长度 / m'}, ...
                ColumnWidth = {'auto', 'auto', '1x'}, ...
                ColumnEditable = false, RowName = {});
        end

        function syncChartTabs(panel, result)
            specs = result.ChartSpecs;
            newKeys = string({specs.Key}).';
            newTitles = string({specs.Title}).';
            previousKey = "";
            if ~isempty(panel.ChartKeys)
                activeIdx = panel.activeChartIndex();
                if activeIdx >= 1 && activeIdx <= numel(panel.ChartKeys)
                    previousKey = panel.ChartKeys(activeIdx);
                end
            end

            panel.IsSyncingChartSelection = true;
            cleanup = onCleanup(@() panel.clearSyncFlag());

            if ~isequal(panel.ChartKeys, newKeys)
                delete(panel.ChartTabGroup.Children);
                n = numel(specs);
                tabs = gobjects(n, 1);
                axesList = gobjects(n, 1);
                for index = 1:n
                    tabs(index) = uitab(panel.ChartTabGroup, Title = newTitles(index));
                    tabGrid = uigridlayout(tabs(index), [1, 1], Padding = [6, 6, 6, 6]);
                    axesList(index) = uiaxes(tabGrid);
                end
                panel.ChartTabs = tabs;
                panel.ChartAxes = axesList;
                panel.ChartKeys = newKeys;

                panel.CurveDropDown.ItemsData = {};
                panel.CurveDropDown.Items = cellstr(newTitles);
                panel.CurveDropDown.ItemsData = cellstr(newKeys);
            end

            targetIndex = find(newKeys == previousKey, 1);
            if isempty(targetIndex)
                % 首次加载优先对齐纯侧向力，若无则取首个标签
                targetIndex = find(newKeys == "pure_lateral", 1);
                if isempty(targetIndex)
                    targetIndex = 1;
                end
            end
            panel.ChartTabGroup.SelectedTab = panel.ChartTabs(targetIndex);
            panel.CurveDropDown.Value = char(newKeys(targetIndex));
            panel.ChartRendered = false(numel(newKeys), 1);
        end

        function onChartTabChanged(panel)
            if panel.IsSyncingChartSelection || isempty(panel.ChartKeys) || ...
                    isempty(fieldnames(panel.LastCharacteristics))
                return
            end
            activeIndex = panel.activeChartIndex();
            panel.IsSyncingChartSelection = true;
            cleanup = onCleanup(@() panel.clearSyncFlag());
            panel.CurveDropDown.Value = char(panel.ChartKeys(activeIndex));
            panel.ensureChartRendered(activeIndex);
            panel.Axes = panel.ChartAxes(activeIndex);
            panel.LastPreview = panel.buildLastPreview(panel.LastCharacteristics, panel.ChartKeys(activeIndex));
        end

        function onCurveDropDownChanged(panel)
            if panel.IsSyncingChartSelection || isempty(panel.ChartKeys)
                return
            end
            panel.selectChart(string(panel.CurveDropDown.Value));
        end

        function index = activeChartIndex(panel)
            if isempty(panel.ChartTabs)
                index = 1;
                return
            end
            selected = panel.ChartTabGroup.SelectedTab;
            index = find(panel.ChartTabs == selected, 1);
            if isempty(index)
                index = 1;
            end
        end

        function ensureChartRendered(panel, index)
            if index < 1 || index > numel(panel.ChartKeys) || panel.ChartRendered(index)
                return
            end
            plotTireCharacteristicChart(panel.ChartAxes(index), ...
                panel.LastCharacteristics, panel.ChartKeys(index));
            panel.ChartRendered(index) = true;
        end

        function clearSyncFlag(panel)
            panel.IsSyncingChartSelection = false;
        end

        function profile = selectedProfile(panel)
            names = string({panel.Profiles.Name});
            index = find(names == string(panel.ProfileDropDown.Value), 1);
            assert(~isempty(index), "FSAE:TirePanel:NoProfile", "请先安装并选择轮胎档案。");
            profile = panel.Profiles(index);
        end

        function preview = buildLastPreview(~, result, chartKey)
            preview = struct( ...
                "ChartKey", chartKey, ...
                "X", [], ...
                "Y", [], ...
                "Labels", strings(0, 1), ...
                "XLabel", "", ...
                "Title", "", ...
                "Note", result.Note, ...
                "OutOfDomainPercent", result.OutOfDomainPercent);
            loadLabels = compose("Fz = %.0f N", result.NormalLoadsN);
            switch chartKey
                case "pure_longitudinal"
                    preview.X = result.Kappa;
                    preview.Y = result.PureLongitudinal.Fx;
                    preview.Labels = loadLabels(:);
                    preview.XLabel = "滑移率 kappa / 1";
                    preview.Title = "纯纵向特性";
                case "pure_lateral"
                    preview.X = result.AlphaDeg;
                    preview.Y = result.PureLateral.Fy;
                    preview.Labels = loadLabels(:);
                    preview.XLabel = "侧偏角 alpha / deg";
                    preview.Title = "纯侧向特性";
                case "longitudinal_load_sensitivity"
                    preview.X = result.Kappa;
                    preview.Y = result.PureLongitudinal.MuX;
                    preview.Labels = loadLabels(:);
                    preview.XLabel = "滑移率 kappa / 1";
                    preview.Title = "纵向载荷敏感性";
                case "lateral_load_sensitivity"
                    preview.X = result.AlphaDeg;
                    preview.Y = result.PureLateral.MuY;
                    preview.Labels = loadLabels(:);
                    preview.XLabel = "侧偏角 alpha / deg";
                    preview.Title = "侧向载荷敏感性";
                case "camber_influence"
                    preview.X = result.AlphaDeg;
                    preview.Y = result.CamberSweep.Fy;
                    preview.Labels = compose("外倾 = %g deg", result.CamberSweep.AnglesDeg(:));
                    preview.XLabel = "侧偏角 alpha / deg";
                    preview.Title = "外倾角影响";
                case {"peak_friction_load", "peak_lateral_friction"}
                    preview.X = result.Characteristics.NormalLoad_N;
                    preview.Y = [result.Characteristics.PeakMuX, result.Characteristics.PeakMuY];
                    preview.Labels = ["PeakMuX"; "PeakMuY"];
                    preview.XLabel = "垂向载荷 Fz / N";
                    preview.Title = "峰值附着系数随载荷变化";
                case "combined_longitudinal"
                    mask = result.CombinedKappa.AnglesDeg >= 0;
                    if ~any(mask), mask = true(size(result.CombinedKappa.AnglesDeg)); end
                    preview.X = result.Kappa;
                    preview.Y = result.CombinedKappa.Fx(:, mask);
                    preview.Labels = compose("alpha = %g deg", result.CombinedKappa.AnglesDeg(mask).');
                    preview.XLabel = "滑移率 kappa / 1";
                    preview.Title = "侧偏工况下纵向力";
                case "combined_lateral"
                    preview.X = result.AlphaDeg;
                    preview.Y = result.CombinedAlpha.Fy;
                    preview.Labels = compose("kappa = %g", result.CombinedAlpha.SlipRatios(:));
                    preview.XLabel = "侧偏角 alpha / deg";
                    preview.Title = "纵滑工况下侧向力";
                case "force_plane"
                    preview.X = result.CombinedKappa.Fx;
                    preview.Y = result.CombinedKappa.Fy;
                    preview.Labels = compose("alpha = %g deg", result.CombinedKappa.AnglesDeg(:));
                    preview.XLabel = "纵向力 Fx / N";
                    preview.Title = "Fx-Fy 联合力平面";
                case "resultant_contour"
                    preview.X = result.CombinedGrid.Kappa;
                    preview.Y = result.CombinedGrid.ForceCoefficient;
                    preview.Labels = "合力系数";
                    preview.XLabel = "滑移率 kappa / 1";
                    preview.Title = "合力系数云图";
                case "relaxation_step"
                    preview.X = result.Relaxation.TimeS;
                    preview.Y = [result.Relaxation.Fx, result.Relaxation.Fy, ...
                        result.Relaxation.FxSteady, result.Relaxation.FySteady];
                    preview.Labels = ["Fx"; "Fy"; "Fx 稳态"; "Fy 稳态"];
                    preview.XLabel = "时间 / s";
                    preview.Title = "松弛阶跃响应";
                case "map_slip_load"
                    preview.X = result.MapCoverage.AlphaDeg;
                    preview.Y = result.MapCoverage.NormalLoadN;
                    preview.Labels = "NormalLoadN";
                    preview.XLabel = "侧偏角 alpha / deg";
                    preview.Title = "TTC Map 滑移角-载荷覆盖";
                case "map_slip_camber"
                    preview.X = result.MapCoverage.AlphaDeg;
                    preview.Y = result.MapCoverage.CamberDeg;
                    preview.Labels = "CamberDeg";
                    preview.XLabel = "侧偏角 alpha / deg";
                    preview.Title = "TTC Map 滑移角-外倾角覆盖";
                case "map_lateral_samples"
                    preview.X = result.MapCoverage.NormalLoadN;
                    preview.Y = result.MapCoverage.LateralCoefficient;
                    preview.Labels = "Fy / Fz";
                    preview.XLabel = "垂向载荷 Fz / N";
                    preview.Title = "TTC Map 侧向力样本覆盖";
                case "map_force_samples"
                    preview.X = result.MapCoverage.Fx;
                    preview.Y = result.MapCoverage.Fy;
                    preview.Labels = "MapFy";
                    preview.XLabel = "图谱力 Fx / N";
                    preview.Title = "TTC Map 原始样本力分布";
            end
        end

        function updateDetails(panel, profile, result)
            [re, r0] = resolveTireProfileRadii(profile);
            radiusLine = sprintf('有效滚动半径 %.3f m、标称自由半径 %.3f m（默认应用时同步到 Tire.EffectiveRadius / Tire.UnloadedRadius）；', ...
                re, r0);
            details = [string(profile.TireID); ...
                sprintf('%s参考载荷 %.1f N；输入胎压 %.2f kPa；轮辋 %.1f inch。', ...
                    radiusLine, profile.Reference.NormalLoadN, ...
                    profile.InputPressurePa / 1000, profile.RimWidthIn); ...
                sprintf('当前扫描载荷：%s；基准外倾角 %g deg；路面附着缩放 %.2f，摩擦上限 %g。', ...
                    strjoin(compose('%.0f N', result.NormalLoadsN), '、'), ...
                    result.CamberDeg, result.RoadGripScale, result.RoadMuLimit); ...
                "MF62 为项目现有等效模型，采用 Pacejka 形式与摩擦椭圆联合滑移约束。"; ...
                "侧向数据：" + string(profile.TargetDataScope); ...
                "纵向数据：" + string(profile.LongitudinalDataScope); ...
                "联合滑移：" + string(profile.CombinedDataScope)];
            if isfield(panel.Relaxation, "LongitudinalIsMeasured") && ...
                    ~panel.Relaxation.LongitudinalIsMeasured
                details(end + 1) = "纵向松弛长度来自 43100 等效数据及胎体刚度假设，为可调估算初值。";
            end
            if string(panel.ModelDropDown.Value) == "mf62_relaxation"
                details(end + 1) = "整车使用四轮 8 状态一阶有效滑移模型；GGV 和控制器预测使用稳态近似。";
            end
            if strlength(result.Note) > 0
                details(end + 1) = result.Note;
            end
            panel.DetailsArea.Value = cellstr(details);
        end

        function updateDetailsFallback(panel, profile, messageText)
            details = [string(profile.TireID); ...
                sprintf('输入胎压 %.2f kPa；轮辋 %.1f inch。', ...
                    profile.InputPressurePa / 1000, profile.RimWidthIn); ...
                "错误：" + string(messageText)];
            panel.DetailsArea.Value = cellstr(details);
        end

        function runSafely(panel, action)
            try
                action();
            catch exception
                panel.StatusLabel.Text = string(exception.message);
            end
        end
    end
end

function loads = parseNormalLoadsInput(textValue)
raw = strtrim(string(textValue));
if strlength(raw) == 0
    loads = [];
    return
end
tokens = regexp(raw, '[,;\s，；]+', 'split');
tokens = tokens(strlength(tokens) > 0);
assert(~isempty(tokens), "FSAE:TirePanel:InvalidNormalLoads", ...
    "多载荷列表格式无效，请输入逗号或空格分隔的非负数值（例如：400, 600, 800）。");
values = str2double(tokens);
assert(all(isfinite(values)) && all(values >= 0), "FSAE:TirePanel:InvalidNormalLoads", ...
    "多载荷列表必须全部为有限非负数值（例如：400, 600, 800）。");
loads = sort(unique(values(:).'));
end

function labels = formatProfileLabels(profiles)
n = numel(profiles);
labels = strings(n, 1);
for index = 1:n
    p = profiles(index);
    hasDrive = isfield(p, "LongitudinalDataScope") && ...
        contains(string(p.LongitudinalDataScope), "Measured", IgnoreCase = true);
    if hasDrive
        scopeTag = "全维实测";
    else
        scopeTag = "纯侧向+代用";
    end
    labels(index) = sprintf("R%d | %s [%s]", p.TTCRound, string(p.TireID), scopeTag);
end
end

function ax = createCharacteristicTabAxes(tabHandle)
ax = axes(Parent = tabHandle);
end
