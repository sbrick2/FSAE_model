classdef (Hidden, Sealed) Integrations
    %INTEGRATIONS 轮胎、悬架几何与赛事回放子应用的联动。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function openRaceReplay(app)
            app.ModuleTabGroup.SelectedTab = app.RaceReplayTab;
            fsaeApp.Integrations.updateRaceReplay(app, false);
        end

        function onModuleChanged(app)
            if app.ModuleTabGroup.SelectedTab == app.TireModelTab
                fsaeApp.Integrations.openTireModel(app);
            end
            if app.ModuleTabGroup.SelectedTab == app.SuspensionGeometryTab
                fsaeApp.Integrations.openSuspensionGeometry(app);
            end
            if app.ModuleTabGroup.SelectedTab == app.RaceReplayTab
                fsaeApp.Integrations.updateRaceReplay(app, false);
            elseif ~isempty(app.RaceReplayApp) && isvalid(app.RaceReplayApp) && ...
                    app.RaceReplayApp.State == "Playing"
                app.RaceReplayApp.pausePlayback();
            end
        end

        function openSuspensionGeometry(app)
            if isempty(app.SuspensionGeometryApp)
                app.SuspensionGeometryApp = suspensionGeometryGUI( ...
                    Parent=app.SuspensionGeometryTab, ...
                    CanImport=@()~app.IsRunning, ...
                    OnVehicleImport=@(receipt)fsaeApp.Integrations.onSuspensionImported(app, receipt));
            end
        end

        function openTireModel(app)
            if isempty(app.TireModelApp)
                app.TireModelApp = FSAETireModelPanel(app.TireModelTab, ...
                    DictionaryPath = fullfile(app.ProjectRoot, "data", "VehicleData.sldd"), ...
                    BeforeApply = @(model) fsaeApp.Integrations.validateTireModelSelection(app, model), ...
                    OnApplied = @(selection) fsaeApp.Integrations.onTireModelApplied(app, selection));
            end
            app.TireModelApp.setModel(string(app.TireDropDown.Value));
        end

        function restoreTireModelSelection(app)
            try
                dictionary = Simulink.data.dictionary.open( ...
                    fullfile(app.ProjectRoot, "data", "VehicleData.sldd"));
                cleanup = onCleanup(@() close(dictionary));
                selection = getValue(getEntry(getSection(dictionary, "Design Data"), "TireSelection"));
                [modelName, modelMode] = resolveTireModelMode(selection.ModelMode);
                if modelMode >= 1 && modelMode <= 3
                    app.TireDropDown.Value = char(modelName);
                    fsaeApp.TimeDomainSimulation.synchronizeConfiguration(app, "tire");
                end
            catch
                % 字典读取失败时保持界面默认轮胎配置，避免阻塞启动。
            end
        end

        function validateTireModelSelection(app, model)
            assert(~app.IsRunning, "FSAE:App:SimulationRunning", ...
                "仿真运行期间不能更改轮胎选择。");
            assert(string(app.EventDropDown.Value) ~= "braking" || model ~= "ttc_map", ...
                "FSAE:App:BrakingTireModel", ...
                "制动测试仅支持 MF62 稳态或松弛模型。请更换轮胎模型或时域测试项目。");
        end

        function onTireModelApplied(app, selection)
            [modelName, modelMode] = resolveTireModelMode(selection.ModelMode);
            if modelMode >= 1 && modelMode <= 3
                app.TireDropDown.Value = char(modelName);
                fsaeApp.TimeDomainSimulation.synchronizeConfiguration(app, "tire");
            end
            radiusSuffix = "";
            if isfield(selection, "RadiusSynchronized") && selection.RadiusSynchronized
                preservedCount = fsaeApp.VehicleParameters.syncVehicleParameterCatalogPreservingEdits(app);
                radiusSuffix = sprintf("，有效/自由半径 %.3f/%.3f m", ...
                    selection.EffectiveRadiusM, selection.UnloadedRadiusM);
                if preservedCount > 0
                    radiusSuffix = radiusSuffix + sprintf("（已保留 %d 项未保存参数修改）", preservedCount);
                end
            end
            fsaeApp.ResultSupport.appendLog(app, "轮胎选择已保存：" + string(selection.ProfileName) + ...
                "，" + string(app.TireDropDown.Value) + radiusSuffix);
        end

        function onSuspensionImported(app,receipt)
            app.SuspensionKinematicsCheckBox.Value = receipt.Profile.Enabled;
            fsaeApp.Integrations.refreshSuspensionProfileStatus(app);
            fsaeApp.VehicleParameters.syncVehicleParameterCatalogPreservingEdits(app);
            fsaeApp.ResultSupport.appendLog(app, "悬架曲线已导入："+receipt.Source+ ...
                "；字典备份："+receipt.BackupPath);
        end

        function refreshSuspensionProfileStatus(app)
            try
                dictionary=Simulink.data.dictionary.open( ...
                    fullfile(app.ProjectRoot,"data","VehicleData.sldd"));
                cleanup=onCleanup(@()close(dictionary));
                vehicle=getValue(getEntry(getSection(dictionary,"Design Data"),'Vehicle'));
                if isfield(vehicle,'SuspensionKinematics') && vehicle.SuspensionKinematics.Enabled
                    profile=vehicle.SuspensionKinematics;
                    [~,name,ext]=fileparts(string(profile.Source));
                    app.SuspensionKinematicsCheckBox.Text="悬架几何："+name+ext;
                    app.SuspensionKinematicsCheckBox.Tooltip=sprintf( ...
                        '已导入 %s；有效轮跳 %.1f～%.1f mm。取消勾选只关闭本次运行。', ...
                        profile.Source,profile.RuntimeTable([1 end],1)*1000);
                else
                    app.SuspensionKinematicsCheckBox.Text="启用悬架几何（尚未导入 / 已停用）";
                end
            catch
                app.SuspensionKinematicsCheckBox.Text="启用悬架几何（无法读取字典）";
            end
        end

        function updateRaceReplay(app, forceReload)
            if isempty(fieldnames(app.CurrentResult)), return; end
            app.RaceReplayResultLabel.Text = char("当前结果：" + app.CurrentResultFile);
            app.RaceReplayResultLabel.Tooltip = char(app.CurrentResultFile);
            try
                if ~isempty(app.RaceReplayApp) && isvalid(app.RaceReplayApp)
                    if forceReload || app.RaceReplayApp.Data.SourceFile ~= app.CurrentResultFile
                        app.RaceReplayApp.loadResult(app.CurrentResult);
                    end
                else
                    if ~isempty(app.ReplayPlaceholder) && isgraphics(app.ReplayPlaceholder)
                        delete(app.ReplayPlaceholder);
                    end
                    app.ReplayPlaceholder = [];
                    app.ReplayHost.RowHeight = {'1x'};
                    replay = FSAERaceReplayApp(app.CurrentResult, ...
                        Parent = app.ReplayHost, ProjectRoot = app.ProjectRoot);
                    app.RaceReplayApp = replay;
                end
            catch exception
                if ~isempty(app.RaceReplayApp) && isvalid(app.RaceReplayApp)
                    delete(app.RaceReplayApp);
                end
                app.RaceReplayApp = [];
                fsaeApp.Integrations.showReplayPlaceholder(app, "该结果无法回放：" + string(exception.message));
                fsaeApp.ResultSupport.appendLog(app, "回放加载失败：" + string(exception.message));
            end
        end

        function showReplayPlaceholder(app, message)
            delete(app.ReplayHost.Children);
            app.ReplayPlaceholder = uigridlayout(app.ReplayHost, [3, 1], ...
                RowHeight = {'1x', 90, '1x'}, Padding = [20, 20, 20, 20]);
            hint = uilabel(app.ReplayPlaceholder, Text = message, WordWrap = "on", ...
                HorizontalAlignment = "center", FontSize = 16);
            hint.Layout.Row = 2;
            buttons = uigridlayout(app.ReplayPlaceholder, [1, 3], ...
                ColumnWidth = {'1x', 200, '1x'}, RowHeight = {36}, Padding = [0, 0, 0, 0]);
            buttons.Layout.Row = 3;
            button = uibutton(buttons, Text = "选择时域结果文件", ...
                ButtonPushedFcn = @(~, ~) fsaeApp.TimeDomainResults.browseResult(app));
            button.Layout.Column = 2;
        end
    end
end
