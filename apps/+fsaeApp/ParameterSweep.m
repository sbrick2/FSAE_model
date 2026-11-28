classdef (Hidden, Sealed) ParameterSweep
    %PARAMETERSWEEP 准静态参数扫描配置、控件联动与结果绘制。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function cfg = buildQuasiStaticSweepConfig(app)
            %BUILDQUASISTATICSWEEPCONFIG 将参数扫描控件转换为脚本配置。
            mode = lower(string(app.QuasiSweepModeDropDown.Value));
            parameter1Path = string( ...
                app.QuasiSweepParameter1DropDown.Value);
            parameter1Values = createSweepValues( ...
                app.QuasiSweepParameter1StartField.Value, ...
                app.QuasiSweepParameter1StopField.Value, ...
                app.QuasiSweepParameter1StepField.Value);

            parameter2Path = "none";
            parameter2Unit = "1";
            parameter2Values = NaN;
            if mode == "double"
                parameter2Path = string( ...
                    app.QuasiSweepParameter2DropDown.Value);
                assert(parameter1Path ~= parameter2Path, ...
                    "FSAE:App:DuplicateSweepParameter", ...
                    "双参数扫描必须选择两个不同的参数。");
                parameter2Unit = string(erase( ...
                    app.QuasiSweepParameter2UnitLabel.Text, "单位："));
                parameter2Values = createSweepValues( ...
                    app.QuasiSweepParameter2StartField.Value, ...
                    app.QuasiSweepParameter2StopField.Value, ...
                    app.QuasiSweepParameter2StepField.Value);
            end

            cfg = struct( ...
                "ScanMode", mode, ...
                "EventName", lower(string(app.QuasiSweepEventDropDown.Value)), ...
                "Parameter1Path", parameter1Path, ...
                "Parameter1Unit", string( ...
                    erase(app.QuasiSweepParameter1UnitLabel.Text, "单位：")), ...
                "Parameter1Start", parameter1Values(1), ...
                "Parameter1Stop", parameter1Values(end), ...
                "Parameter1Step", ...
                    app.QuasiSweepParameter1StepField.Value, ...
                "Parameter2Path", parameter2Path, ...
                "Parameter2Unit", parameter2Unit, ...
                "Parameter2Start", parameter2Values(1), ...
                "Parameter2Stop", parameter2Values(end), ...
                "Parameter2Step", ...
                    app.QuasiSweepParameter2StepField.Value, ...
                "CaseCount", numel(parameter1Values) * ...
                    max(1, numel(parameter2Values)), ...
                "ShowSummaryPlot", true, ...
                "FigureVisible", "on", ...
                "SaveResults", logical(app.QuasiSaveCheckBox.Value), ...
                "StoreCaseDetails", true);
        end

        function catalog = listQuasiStaticSweepParameterCatalog(app)
            %LISTQUASISTATICSWEEPPARAMETERCATALOG 返回 GUI 可扫描参数目录。
            catalog = fsaeApp.ParameterSweep.quasiSweepParameterCatalog(app);
        end

        function displayQuasiStaticSweepResults(app, results, scanConfig)
            %DISPLAYQUASISTATICSWEEPRESULTS 在 GUI 中显示本次参数扫描结果。
            assert(isstruct(results) && ~isempty(results), ...
                "FSAE:App:EmptySweepResult", "参数扫描没有返回结果。");
            requiredFields = {'Success', 'LapTime', ...
                'Parameter1Value', 'Parameter2Value'};
            assert(all(isfield(results, requiredFields)), ...
                "FSAE:App:InvalidSweepResult", ...
                "参数扫描结果缺少绘图所需字段。");
            assert(isstruct(scanConfig) && all(isfield(scanConfig, ...
                {'Mode', 'Event', 'Parameter1', 'Parameter2'})), ...
                "FSAE:App:InvalidSweepConfig", ...
                "参数扫描配置缺少绘图所需字段。");

            mode = lower(string(scanConfig.Mode));
            parameter1 = string(scanConfig.Parameter1);
            parameter2 = string(scanConfig.Parameter2);
            p1 = double([results.Parameter1Value]).';
            p2 = double([results.Parameter2Value]).';
            lapTime = double([results.LapTime]).';
            valid = logical([results.Success]).' & ...
                isfinite(p1) & isfinite(lapTime);
            if mode == "double"
                valid = valid & isfinite(p2);
            end
            assert(any(valid), "FSAE:App:NoSweepPlotResult", ...
                "参数扫描没有可绘制的成功工况。");

            cla(app.QuasiSweepResultAxes);
            axis(app.QuasiSweepResultAxes, "normal");
            colorbar(app.QuasiSweepResultAxes, "off");

            if mode == "single"
                [parameterValues, order] = sort(p1(valid));
                eventTimes = lapTime(valid);
                plot(app.QuasiSweepResultAxes, parameterValues, ...
                    eventTimes(order), "-o", "LineWidth", 1.2);
                xlabel(app.QuasiSweepResultAxes, parameter1, ...
                    "Interpreter", "none");
                ylabel(app.QuasiSweepResultAxes, "Event time (s)");
            else
                parameter1Values = unique(p1(valid), "sorted");
                parameter2Values = unique(p2(valid), "sorted");
                [~, row] = ismember(p2(valid), parameter2Values);
                [~, column] = ismember(p1(valid), parameter1Values);
                lapTimeGrid = accumarray([row(:), column(:)], ...
                    lapTime(valid), ...
                    [numel(parameter2Values), numel(parameter1Values)], ...
                    @min, NaN);
                imagesc(app.QuasiSweepResultAxes, parameter1Values, ...
                    parameter2Values, lapTimeGrid);
                set(app.QuasiSweepResultAxes, "YDir", "normal");
                sweepColorbar = colorbar(app.QuasiSweepResultAxes);
                sweepColorbar.Label.String = "Event time (s)";
                xlabel(app.QuasiSweepResultAxes, parameter1, ...
                    "Interpreter", "none");
                ylabel(app.QuasiSweepResultAxes, parameter2, ...
                    "Interpreter", "none");
            end
            grid(app.QuasiSweepResultAxes, "on");
            box(app.QuasiSweepResultAxes, "on");
            title(app.QuasiSweepResultAxes, ...
                "准静态参数扫描：" + fsaeApp.ResultSupport.trackDisplayName(scanConfig.Event), ...
                "Interpreter", "none");

            bestLapTime = min(lapTime(valid));
            fsaeApp.ResultSupport.appendQuasiLog(app, sprintf( ...
                '结果图已生成：成功 %d / %d，最佳圈时 %.3f s', ...
                nnz(valid), numel(results), bestLapTime));
            app.QuasiTabGroup.SelectedTab = app.QuasiSweepTab;
            fsaeApp.ResultSupport.appendQuasiLog(app, '本次参数扫描结果已显示在参数扫描页。');
            drawnow;
        end

        function runQuasiStaticParameterSweep(app)
            %RUNQUASISTATICPARAMETERSWEEP 从 GUI 启动参数扫描脚本。
            if app.IsRunning
                return
            end
            try
                cfg = app.buildQuasiStaticSweepConfig();
            catch exception
                app.QuasiStatusLabel.Text = char( ...
                    "配置无效：" + string(exception.message));
                uialert(app.UIFigure, exception.message, "参数扫描配置无效");
                return
            end
            app.IsRunning = true;
            busyCleanup = onCleanup(@() fsaeApp.TimeDomainSimulation.endBusyRun(app, true));
            fsaeApp.QuasiStaticSimulation.setQuasiStaticBusyState(app, true);
            app.QuasiTabGroup.SelectedTab = app.QuasiSweepTab;
            app.QuasiStatusLabel.Text = '正在运行参数扫描，请稍候…';
            fsaeApp.ResultSupport.appendQuasiLog(app, sprintf( ...
                '开始参数扫描：%s，%s，预计 %d 个工况。', ...
                cfg.ScanMode, cfg.EventName, cfg.CaseCount));
            drawnow;

            summaryFigure = [];
            FSAE_GUI_SWEEP_CONFIG = cfg; %#ok<NASGU>
            scriptPath = fullfile(app.ProjectRoot, "simulation", ...
                "quasi_static", "simulation", "runLapTimeParameterSweep.m");
            try
                run(scriptPath);
                if ~isvalid(app) || ~isgraphics(app.UIFigure)
                    if ~isempty(summaryFigure) && isgraphics(summaryFigure, "figure")
                        close(summaryFigure);
                    end
                    return
                end
                app.displayQuasiStaticSweepResults(results, scanConfig);
                if cfg.SaveResults
                    app.QuasiStatusLabel.Text = ...
                        '参数扫描完成，结果已显示在参数扫描页。';
                else
                    app.QuasiStatusLabel.Text = ...
                        '参数扫描完成（未保存），结果已显示在参数扫描页。';
                end
                fsaeApp.ResultSupport.appendQuasiLog(app, '参数扫描完成。');
            catch exception
                if ~isempty(summaryFigure) && isgraphics(summaryFigure, "figure")
                    close(summaryFigure);
                end
                if isvalid(app) && isgraphics(app.UIFigure)
                    app.QuasiStatusLabel.Text = char("参数扫描失败：" + ...
                        string(exception.message));
                    fsaeApp.ResultSupport.appendQuasiLog(app, "参数扫描失败：" + string(exception.message));
                    uialert(app.UIFigure, exception.message, "参数扫描失败");
                end
            end
        end

        function createQuasiSweepParameterPanel(app, parent, index)
            catalog = fsaeApp.ParameterSweep.quasiSweepParameterCatalog(app);
            panel = uipanel(parent, ...
                "Title", sprintf("参数 %d", index), ...
                "FontWeight", "bold");
            panel.Layout.Column = index;
            gridLayout = uigridlayout(panel, [4, 3]);
            gridLayout.ColumnWidth = {'1x', '1x', '1x'};
            gridLayout.RowHeight = {34, 22, 34, '1x'};
            gridLayout.Padding = [10, 8, 10, 8];
            gridLayout.RowSpacing = 4;
            gridLayout.ColumnSpacing = 8;

            parameterDropDown = uidropdown(gridLayout, ...
                "Items", cellstr(catalog.Label), ...
                "ItemsData", cellstr(catalog.Path), ...
                "Value", char(catalog.Path(index)), ...
                "ValueChangedFcn", @(~, ~) ...
                    fsaeApp.ParameterSweep.applyQuasiSweepParameterDefaults(app, index));
            parameterDropDown.Layout.Row = 1;
            parameterDropDown.Layout.Column = [1, 3];

            pointCountLabel = uilabel(gridLayout, ...
                "Text", "点数：—", ...
                "HorizontalAlignment", "center", ...
                "FontWeight", "bold", ...
                "FontColor", [0.10, 0.36, 0.56]);
            pointCountLabel.Layout.Row = 4;
            pointCountLabel.Layout.Column = 3;

            headers = ["起点", "终点", "步长"];
            for column = 1:3
                header = uilabel(gridLayout, ...
                    "Text", headers(column), ...
                    "HorizontalAlignment", "center", ...
                    "FontColor", [0.36, 0.40, 0.46]);
                header.Layout.Row = 2;
                header.Layout.Column = column;
            end

            startField = uieditfield(gridLayout, "numeric", ...
                "ValueChangedFcn", @(~, ~) ...
                    fsaeApp.ParameterSweep.refreshQuasiSweepControls(app));
            startField.Layout.Row = 3;
            startField.Layout.Column = 1;
            stopField = uieditfield(gridLayout, "numeric", ...
                "ValueChangedFcn", @(~, ~) ...
                    fsaeApp.ParameterSweep.refreshQuasiSweepControls(app));
            stopField.Layout.Row = 3;
            stopField.Layout.Column = 2;
            stepField = uieditfield(gridLayout, "numeric", ...
                "Limits", [eps, Inf], ...
                "ValueChangedFcn", @(~, ~) ...
                    fsaeApp.ParameterSweep.refreshQuasiSweepControls(app));
            stepField.Layout.Row = 3;
            stepField.Layout.Column = 3;
            unitLabel = uilabel(gridLayout, ...
                "Text", "单位：—", ...
                "HorizontalAlignment", "center", ...
                "FontColor", [0.26, 0.31, 0.37]);
            unitLabel.Layout.Row = 4;
            unitLabel.Layout.Column = [1, 2];

            if index == 1
                app.QuasiSweepParameter1DropDown = parameterDropDown;
                app.QuasiSweepParameter1StartField = startField;
                app.QuasiSweepParameter1StopField = stopField;
                app.QuasiSweepParameter1StepField = stepField;
                app.QuasiSweepParameter1UnitLabel = unitLabel;
                app.QuasiSweepParameter1PointCountLabel = pointCountLabel;
            else
                app.QuasiSweepParameter2DropDown = parameterDropDown;
                app.QuasiSweepParameter2StartField = startField;
                app.QuasiSweepParameter2StopField = stopField;
                app.QuasiSweepParameter2StepField = stepField;
                app.QuasiSweepParameter2UnitLabel = unitLabel;
                app.QuasiSweepParameter2PointCountLabel = pointCountLabel;
            end
        end

        function applyQuasiSweepParameterDefaults(app, index)
            catalog = fsaeApp.ParameterSweep.quasiSweepParameterCatalog(app);
            if index == 1
                path = string(app.QuasiSweepParameter1DropDown.Value);
            else
                path = string(app.QuasiSweepParameter2DropDown.Value);
            end
            row = find(catalog.Path == path, 1);
            assert(~isempty(row), "FSAE:App:UnknownSweepParameter", ...
                "未知参数扫描字段：%s", path);

            if index == 1
                app.QuasiSweepParameter1StartField.Value = ...
                    catalog.Start(row);
                app.QuasiSweepParameter1StopField.Value = catalog.Stop(row);
                app.QuasiSweepParameter1StepField.Value = catalog.Step(row);
                app.QuasiSweepParameter1UnitLabel.Text = ...
                    char("单位：" + catalog.Unit(row));
            else
                app.QuasiSweepParameter2StartField.Value = ...
                    catalog.Start(row);
                app.QuasiSweepParameter2StopField.Value = catalog.Stop(row);
                app.QuasiSweepParameter2StepField.Value = catalog.Step(row);
                app.QuasiSweepParameter2UnitLabel.Text = ...
                    char("单位：" + catalog.Unit(row));
            end
            fsaeApp.ParameterSweep.refreshQuasiSweepControls(app);
        end

        function refreshQuasiSweepControls(app)
            isDouble = string(app.QuasiSweepModeDropDown.Value) == "double";
            if isDouble
                secondState = "on";
            else
                secondState = "off";
            end
            secondControls = [app.QuasiSweepParameter2DropDown, ...
                app.QuasiSweepParameter2StartField, ...
                app.QuasiSweepParameter2StopField, ...
                app.QuasiSweepParameter2StepField];
            for control = reshape(secondControls, 1, [])
                control.Enable = secondState;
            end

            try
                cfg = app.buildQuasiStaticSweepConfig();
                values1 = createSweepValues(cfg.Parameter1Start, ...
                    cfg.Parameter1Stop, cfg.Parameter1Step);
                app.QuasiSweepParameter1PointCountLabel.Text = ...
                    char(sprintf("点数：%d", numel(values1)));
                if isDouble
                    values2 = createSweepValues(cfg.Parameter2Start, ...
                        cfg.Parameter2Stop, cfg.Parameter2Step);
                    app.QuasiSweepParameter2PointCountLabel.Text = ...
                        char(sprintf("点数：%d", numel(values2)));
                    app.QuasiSweepParameter2PointCountLabel.FontColor = ...
                        [0.10, 0.36, 0.56];
                else
                    app.QuasiSweepParameter2PointCountLabel.Text = ...
                        '点数：未启用';
                    app.QuasiSweepParameter2PointCountLabel.FontColor = ...
                        [0.48, 0.51, 0.56];
                end
                app.QuasiSweepCaseCountLabel.Text = char(sprintf( ...
                    "预计工况数：%d", cfg.CaseCount));
                app.QuasiSweepCaseCountLabel.FontColor = [0.10, 0.36, 0.56];
                if ~app.IsRunning
                    app.QuasiSweepRunButton.Enable = "on";
                end
            catch exception
                app.QuasiSweepParameter1PointCountLabel.Text = '点数：—';
                app.QuasiSweepParameter2PointCountLabel.Text = '点数：—';
                app.QuasiSweepCaseCountLabel.Text = char( ...
                    "配置无效：" + string(exception.message));
                app.QuasiSweepCaseCountLabel.FontColor = [0.72, 0.16, 0.12];
                app.QuasiSweepRunButton.Enable = "off";
            end
        end

        function catalog = quasiSweepParameterCatalog(app)
            if isempty(app.QuasiSweepCatalog)
                app.QuasiSweepCatalog = listQuasiStaticSweepParameters( ...
                    app.ProjectRoot);
            end
            catalog = app.QuasiSweepCatalog;
        end
    end
end
