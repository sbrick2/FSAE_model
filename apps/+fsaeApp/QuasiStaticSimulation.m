classdef (Hidden, Sealed) QuasiStaticSimulation
    %QUASISTATICSIMULATION 准静态圈速、GGV 配置与运行入口。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function cfg = buildQuasiStaticConfig(app)
            %BUILDQUASISTATICCONFIG 将准静态界面选择转换为脚本配置。
            cfg = struct( ...
                "EventName", lower(string(app.QuasiEventDropDown.Value)), ...
                "GGVFile", string(app.QuasiGGVFileField.Value), ...
                "SampleDistance", NaN, ...
                "InitialSpeed", 0.0, ...
                "FinalSpeed", NaN, ...
                "PassCount", round(app.QuasiPassCountField.Value), ...
                "MaximumSpeed", app.QuasiMaximumSpeedField.Value, ...
                "FigureVisible", "on", ...
                "SaveResults", logical(app.QuasiSaveCheckBox.Value), ...
                "OutputFolder", "");
        end

        function runQuasiStaticLapTime(app)
            if app.IsRunning
                return
            end
            cfg = app.buildQuasiStaticConfig();
            app.IsRunning = true;
            busyCleanup = onCleanup(@() fsaeApp.TimeDomainSimulation.endBusyRun(app, true));
            fsaeApp.QuasiStaticSimulation.setQuasiStaticBusyState(app, true);
            app.QuasiStatusLabel.Text = '正在运行准静态圈速…';
            fsaeApp.ResultSupport.appendQuasiLog(app, "开始运行：" + cfg.EventName);
            drawnow;

            FSAE_GUI_QUASI_CONFIG = cfg; %#ok<NASGU>
            quasiStaticResult = struct;
            resultPath = "";
            figureHandle = [];
            scriptPath = fullfile(app.ProjectRoot, "simulation", ...
                "quasi_static", "simulation", "runQuasiStaticLapTime.m");
            try
                run(scriptPath);
                if ~isvalid(app) || ~isgraphics(app.UIFigure), return; end
                app.refreshQuasiStaticResults();
                if strlength(string(resultPath)) > 0 && isfile(resultPath)
                    app.loadQuasiStaticResult(resultPath);
                else
                    app.CurrentQuasiResult = quasiStaticResult;
                    app.CurrentQuasiResultFile = "";
                    fsaeApp.QuasiStaticResults.updateQuasiStaticResult(app, quasiStaticResult, "");
                    fsaeApp.Analysis.updateQuasiAnalysisCatalog(app, quasiStaticResult);
                    fsaeApp.Analysis.refreshAnalysisResultSelectors(app, "quasi_static");
                    app.QuasiStatusLabel.Text = '准静态圈速完成（未保存）';
                end
                app.QuasiTabGroup.SelectedTab = app.QuasiTrackTab;
                fsaeApp.ResultSupport.appendQuasiLog(app, "准静态圈速完成。");
            catch exception
                if ~isempty(figureHandle) && isgraphics(figureHandle, "figure")
                    close(figureHandle);
                end
                if isvalid(app) && isgraphics(app.UIFigure)
                    app.QuasiStatusLabel.Text = char("运行失败：" + ...
                        string(exception.message));
                    fsaeApp.ResultSupport.appendQuasiLog(app, "运行失败：" + string(exception.message));
                    uialert(app.UIFigure, exception.message, "准静态圈速失败");
                end
            end
        end

        function generateQuasiStaticGGV(app)
            %GENERATEQUASISTATICGGV 使用当前 VehicleData 参数生成 GGV。
            if app.IsRunning
                return
            end
            app.IsRunning = true;
            busyCleanup = onCleanup(@() fsaeApp.TimeDomainSimulation.endBusyRun(app, true));
            fsaeApp.QuasiStaticSimulation.setQuasiStaticBusyState(app, true);
            app.QuasiStatusLabel.Text = '正在生成 GGV，请稍候…';
            fsaeApp.ResultSupport.appendQuasiLog(app, '开始生成 GGV（读取当前 VehicleData.sldd 参数）。');
            drawnow;

            figureHandle = [];
            matPath = "";
            FSAE_GUI_GGV_VISIBLE = "on"; %#ok<NASGU>
            scriptPath = fullfile(app.ProjectRoot, "simulation", ...
                "quasi_static", "simulation", "plotCurrentGGV3D.m");
            try
                run(scriptPath);
                if ~isvalid(app) || ~isgraphics(app.UIFigure), return; end
                if strlength(string(matPath)) > 0 && isfile(matPath)
                    app.QuasiGGVFileField.Value = char(matPath);
                    app.QuasiStatusLabel.Text = char( ...
                        "GGV 生成完成，已选择：" + string(matPath));
                    fsaeApp.ResultSupport.appendQuasiLog(app, "GGV 生成完成，已回填文件：" + ...
                        string(matPath));
                else
                    app.QuasiStatusLabel.Text = ...
                        'GGV 生成完成，但未找到保存的 MAT 文件。';
                    fsaeApp.ResultSupport.appendQuasiLog(app, 'GGV 生成完成，但未找到保存的 MAT 文件。');
                end
            catch exception
                if ~isempty(figureHandle) && isgraphics(figureHandle, "figure")
                    close(figureHandle);
                end
                if isvalid(app) && isgraphics(app.UIFigure)
                    app.QuasiStatusLabel.Text = char("GGV 生成失败：" + ...
                        string(exception.message));
                    fsaeApp.ResultSupport.appendQuasiLog(app, "GGV 生成失败：" + string(exception.message));
                    uialert(app.UIFigure, exception.message, "GGV 生成失败");
                end
            end
        end

        function setQuasiStaticBusyState(app, isBusy)
            if ~isvalid(app) || isempty(app.UIFigure) || ~isgraphics(app.UIFigure)
                return
            end
            fsaeApp.TimeDomainSimulation.setBusyState(app, isBusy);
            if ~isBusy
                fsaeApp.ParameterSweep.refreshQuasiSweepControls(app);
            end
        end

        function browseQuasiStaticGGV(app)
            %BROWSEQUASISTATICGGV 从项目根目录选择含 GGV 的 MAT 文件。
            [fileName, folderName] = uigetfile( ...
                {'*.mat', 'GGV MATLAB file (*.mat)'}, ...
                '选择 GGV 文件', app.ProjectRoot);
            if isequal(fileName, 0)
                return
            end

            filePath = string(fullfile(folderName, fileName));
            try
                variables = whos("-file", char(filePath));
                if ~any(string({variables.name}) == "ggv")
                    uialert(app.UIFigure, ...
                        "所选 MAT 文件不包含 ggv 变量：" + filePath, ...
                        "不是 GGV 文件");
                    return
                end
                app.QuasiGGVFileField.Value = char(filePath);
                app.QuasiStatusLabel.Text = char("已选择 GGV：" + filePath);
                fsaeApp.ResultSupport.appendQuasiLog(app, "选择 GGV 文件：" + filePath);
            catch exception
                uialert(app.UIFigure, exception.message, "读取 GGV 文件失败");
            end
        end

        function openLatestQuasiStaticFigure(app, selection)
            switch string(selection)
                case "ggv"
                    root = fullfile(app.ProjectRoot, "results", ...
                        "quasi_static", "ggv");
                case "lap_time"
                    root = fullfile(app.ProjectRoot, "results", ...
                        "quasi_static", "lap_time");
            end
            candidates = dir(fullfile(root, "**", "*.fig"));
            if isempty(candidates)
                uialert(app.UIFigure, "没有找到可打开的 FIG。", ...
                    "没有图形结果");
                return
            end
            [~, newest] = max([candidates.datenum]);
            figurePath = fullfile(candidates(newest).folder, ...
                candidates(newest).name);
            openfig(figurePath, "new", "visible");
        end

        function openCurrentQuasiStaticFigure(app)
            resultPath = app.CurrentQuasiResultFile;
            if strlength(resultPath) == 0
                uialert(app.UIFigure, ...
                    "当前准静态结果没有可关联的 MAT 文件。" + ...
                    "请先保存结果或从历史结果页加载结果。", ...
                    "当前结果没有 FIG");
                return
            end

            [resultFolder, resultStem] = fileparts(char(resultPath));
            figurePath = fullfile(resultFolder, [resultStem, '.fig']);
            if ~isfile(figurePath)
                uialert(app.UIFigure, ...
                    "当前结果对应的 FIG 不存在：" + string(figurePath), ...
                    "当前结果没有 FIG");
                return
            end

            try
                openfig(figurePath, "new", "visible");
                fsaeApp.ResultSupport.appendQuasiLog(app, ...
                    "打开当前准静态 FIG：" + string(figurePath));
            catch exception
                uialert(app.UIFigure, exception.message, ...
                    "打开当前准静态 FIG 失败");
            end
        end
    end
end
