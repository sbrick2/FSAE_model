classdef (Hidden, Sealed) Analysis
    %ANALYSIS 结果比较选择、分析目录与通用分析绘图。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function loadComparisonResult(app, filePath, resultType)
            %LOADCOMPARISONRESULT 独立加载结果 B；空路径恢复单结果分析。
            arguments
                app
                filePath (1, 1) string
                resultType (1, 1) string {mustBeMember(resultType, ...
                    ["time_domain", "quasi_static"])} = "time_domain"
            end
            result = struct;
            if strlength(filePath) > 0
                if resultType == "time_domain"
                    [result, filePath] = loadLapSimulationResult(filePath);
                else
                    loaded = load(filePath, "quasiStaticResult");
                    assert(isfield(loaded, "quasiStaticResult") && ...
                        isstruct(loaded.quasiStaticResult) && isscalar(loaded.quasiStaticResult), ...
                        "FSAE:App:QuasiStaticResult", "MAT 文件不包含有效的 quasiStaticResult。");
                    result = loaded.quasiStaticResult;
                end
            end
            if resultType == "time_domain"
                current = app.CurrentResult;
            else
                current = app.CurrentQuasiResult;
            end
            if ~isempty(fieldnames(current)) && ~isempty(fieldnames(result))
                listRacecarComparisonCatalog(current, result, resultType);
            end
            if resultType == "time_domain"
                app.ComparisonResult = result;
                app.ComparisonResultFile = filePath;
                if ~isempty(fieldnames(current)), fsaeApp.Analysis.updateTimeAnalysisCatalog(app, current); end
                app.AnalysisStatusLabel.Text = '结果选择已更新，请点击绘制到界面。';
            else
                app.QuasiComparisonResult = result;
                app.QuasiComparisonResultFile = filePath;
                if ~isempty(fieldnames(current)), fsaeApp.Analysis.updateQuasiAnalysisCatalog(app, current); end
                app.QuasiAnalysisStatusLabel.Text = '结果选择已更新，请点击绘制到界面。';
            end
            fsaeApp.Analysis.refreshAnalysisResultSelectors(app, resultType);
        end

        function openAnalysis(app)
            if isempty(fieldnames(app.CurrentResult))
                uialert(app.UIFigure, "请先加载一个结果。", "没有结果");
                return
            end
            figureHandle = uifigure("Name", "时域闭环分析", ...
                "Position", [120, 80, 1100, 760]);
            layout = uigridlayout(figureHandle, [1, 1]);
            outputTabs = uitabgroup(layout);
            try
                renderRacecarAnalysisTabs(outputTabs, app.CurrentResult, ...
                    "time_domain", string(app.AnalysisPlotTypeDropDown.Value), ...
                    string(app.AnalysisXAxisDropDown.Value), ...
                    string(app.AnalysisDropDown.Value), ...
                    ComparisonResult = app.ComparisonResult, ...
                    ResultLabels = fsaeApp.Analysis.analysisResultLabels(app, "time_domain"));
                fsaeApp.ResultSupport.appendLog(app, "打开独立分析图窗：" + ...
                    string(app.AnalysisDropDown.Value));
            catch exception
                delete(figureHandle);
                uialert(app.UIFigure, exception.message, "分析绘图失败");
            end
        end

        function renderAnalysisInApp(app)
            %RENDERANALYSISINAPP 按所选格式绘制时域结果。
            if isempty(fieldnames(app.CurrentResult))
                uialert(app.UIFigure, "请先在历史结果页加载一个结果。", ...
                    "没有结果");
                return
            end
            parameter = string(app.AnalysisDropDown.Value);
            try
                [app.AnalysisAxes, plotInfo] = ...
                    renderRacecarAnalysisTabs(app.AnalysisOutputTabGroup, ...
                    app.CurrentResult, "time_domain", ...
                    string(app.AnalysisPlotTypeDropDown.Value), ...
                    string(app.AnalysisXAxisDropDown.Value), parameter, ...
                    ComparisonResult = app.ComparisonResult, ...
                    ResultLabels = fsaeApp.Analysis.analysisResultLabels(app, "time_domain"));
                if isfield(plotInfo, "IsComparison") && plotInfo.IsComparison
                    app.AnalysisSummaryTable = plotInfo.SummaryTable;
                else
                    app.AnalysisSummaryTable = struct("Data", {fsaeApp.Analysis.analysisPlotSummary(app, plotInfo)});
                end
                app.AnalysisStatusLabel.Text = char( ...
                    "已在界面绘制：" + plotInfo.DisplayName + fsaeApp.Analysis.comparisonStatus(app, plotInfo));
                fsaeApp.ResultSupport.appendLog(app, "界面分析完成：" + parameter);
            catch exception
                fsaeApp.Analysis.showAnalysisFailure(app, app.AnalysisOutputTabGroup, ...
                    "时域分析字段不可用", exception.message, "time");
                uialert(app.UIFigure, exception.message, "界面分析失败");
            end
        end

        function area = createAnalysisResultControls(app, parent, resultType)
            area = uigridlayout(parent, [3, 1], ...
                RowHeight = {30, 30, 36}, Padding = [0, 0, 0, 0], RowSpacing = 4);
            area.Layout.Row = 2;
            aGrid = uigridlayout(area, [1, 3], ...
                ColumnWidth = {64, '1x', 100}, Padding = [0, 0, 0, 0]);
            aGrid.Layout.Row = 1;
            uilabel(aGrid, "Text", "结果 A", "HorizontalAlignment", "right");
            a = uidropdown(aGrid, "Items", {'当前已加载结果'}, "ItemsData", {''}, ...
                "ValueChangedFcn", @(~, ~) fsaeApp.Analysis.selectAnalysisResult(app, resultType, "A"));
            uibutton(aGrid, "Text", "浏览 A…", ...
                "ButtonPushedFcn", @(~, ~) fsaeApp.Analysis.browseAnalysisResult(app, resultType, "A"));
            bGrid = uigridlayout(area, [1, 3], ...
                ColumnWidth = {64, '1x', 100}, Padding = [0, 0, 0, 0]);
            bGrid.Layout.Row = 2;
            uilabel(bGrid, "Text", "结果 B", "HorizontalAlignment", "right");
            b = uidropdown(bGrid, "Items", {'无（单结果分析）'}, "ItemsData", {''}, ...
                "ValueChangedFcn", @(~, ~) fsaeApp.Analysis.selectAnalysisResult(app, resultType, "B"));
            uibutton(bGrid, "Text", "浏览 B…", ...
                "ButtonPushedFcn", @(~, ~) fsaeApp.Analysis.browseAnalysisResult(app, resultType, "B"));
            if resultType == "time_domain"
                app.AnalysisResultADropDown = a;
                app.AnalysisResultBDropDown = b;
            else
                app.QuasiAnalysisResultADropDown = a;
                app.QuasiAnalysisResultBDropDown = b;
            end
        end

        function refreshAnalysisResultSelectors(app, resultType)
            if resultType == "time_domain"
                a = app.AnalysisResultADropDown; b = app.AnalysisResultBDropDown;
                files = app.ResultFiles;
                currentFile = app.CurrentResultFile; comparisonFile = app.ComparisonResultFile;
                app.AnalysisExtraResultFiles = unique([app.AnalysisExtraResultFiles; ...
                    currentFile; comparisonFile], "stable");
                files = [files; app.AnalysisExtraResultFiles];
            else
                a = app.QuasiAnalysisResultADropDown; b = app.QuasiAnalysisResultBDropDown;
                files = app.QuasiResultFiles;
                currentFile = app.CurrentQuasiResultFile; comparisonFile = app.QuasiComparisonResultFile;
                app.QuasiAnalysisExtraResultFiles = unique([app.QuasiAnalysisExtraResultFiles; ...
                    currentFile; comparisonFile], "stable");
                files = [files; app.QuasiAnalysisExtraResultFiles];
            end
            files = unique([files; currentFile; comparisonFile], "stable");
            files = files(strlength(files) > 0);
            labels = erase(files, app.ProjectRoot + filesep);
            a.ItemsData = {}; a.Items = cellstr(["当前已加载结果"; labels]);
            a.ItemsData = cellstr([""; files]); a.Value = char(currentFile);
            b.ItemsData = {}; b.Items = cellstr(["无（单结果分析）"; labels]);
            b.ItemsData = cellstr([""; files]); b.Value = char(comparisonFile);
            a.Tooltip = char(currentFile); b.Tooltip = char(comparisonFile);
        end

        function selectAnalysisResult(app, resultType, slot)
            if resultType == "time_domain"
                a = app.AnalysisResultADropDown; b = app.AnalysisResultBDropDown;
            else
                a = app.QuasiAnalysisResultADropDown; b = app.QuasiAnalysisResultBDropDown;
            end
            if slot == "A", path = string(a.Value); else, path = string(b.Value); end
            fsaeApp.Analysis.loadAnalysisSelection(app, path, resultType, slot);
        end

        function browseAnalysisResult(app, resultType, slot)
            [name, folder] = uigetfile({'*.mat', 'MATLAB result (*.mat)'}, ...
                char("选择结果 " + slot), fullfile(app.ProjectRoot, "results"));
            if isequal(name, 0), return; end
            fsaeApp.Analysis.loadAnalysisSelection(app, string(fullfile(folder, name)), resultType, slot);
        end

        function loadAnalysisSelection(app, path, resultType, slot)
            try
                if slot == "B"
                    app.loadComparisonResult(path, resultType);
                elseif strlength(path) > 0 && resultType == "time_domain"
                    app.loadResult(path);
                elseif strlength(path) > 0
                    app.loadQuasiStaticResult(path);
                else
                    fsaeApp.Analysis.refreshAnalysisResultSelectors(app, resultType);
                end
            catch exception
                fsaeApp.Analysis.refreshAnalysisResultSelectors(app, resultType);
                uialert(app.UIFigure, exception.message, "加载分析结果失败");
            end
        end

        function labels = analysisResultLabels(app, resultType)
            if resultType == "time_domain"
                labels = [app.CurrentResultFile, app.ComparisonResultFile];
            else
                labels = [app.CurrentQuasiResultFile, app.QuasiComparisonResultFile];
            end
            labels(strlength(labels) == 0) = "当前未保存结果";
        end

        function status = comparisonStatus(~, plotInfo)
            status = "";
            if isfield(plotInfo, "IsComparison") && plotInfo.IsComparison
                status = "（A/B 对比；差值 B−A；指标见“指标对比”页）";
            end
        end

        function updateTimeAnalysisCatalog(app, result)
            if isempty(fieldnames(app.ComparisonResult))
                [axisCatalog, parameterCatalog] = listRacecarAnalysisCatalog(result, "time_domain");
            else
                [axisCatalog, parameterCatalog] = listRacecarComparisonCatalog( ...
                    result, app.ComparisonResult, "time_domain");
            end
            fsaeApp.Analysis.setAnalysisDropDownCatalog(app, app.AnalysisXAxisDropDown, ...
                axisCatalog, "Distance");
            fsaeApp.Analysis.setAnalysisDropDownCatalog(app, app.AnalysisDropDown, ...
                parameterCatalog, "Vehicle.Speed");
            fsaeApp.Analysis.refreshTimeAnalysisControls(app);
            app.AnalysisStatusLabel.Text = '结果选择已更新，请点击绘制到界面。';
        end

        function updateQuasiAnalysisCatalog(app, result)
            if isempty(fieldnames(app.QuasiComparisonResult))
                [axisCatalog, parameterCatalog] = listRacecarAnalysisCatalog(result, "quasi_static");
            else
                [axisCatalog, parameterCatalog] = listRacecarComparisonCatalog( ...
                    result, app.QuasiComparisonResult, "quasi_static");
            end
            fsaeApp.Analysis.setAnalysisDropDownCatalog(app, app.QuasiAnalysisXAxisDropDown, ...
                axisCatalog, "SpeedProfile.ProgressS");
            fsaeApp.Analysis.setAnalysisDropDownCatalog(app, app.QuasiAnalysisDropDown, ...
                parameterCatalog, "SpeedProfile.Speed");
            fsaeApp.Analysis.refreshQuasiAnalysisControls(app);
            app.QuasiAnalysisStatusLabel.Text = '结果选择已更新，请点击绘制到界面。';
        end

        function refreshTimeAnalysisControls(app)
            isLine = string(app.AnalysisPlotTypeDropDown.Value) == "line";
            if isLine
                app.AnalysisXAxisDropDown.Enable = "on";
            else
                app.AnalysisXAxisDropDown.Enable = "off";
            end
        end

        function refreshQuasiAnalysisControls(app)
            isLine = string(app.QuasiAnalysisPlotTypeDropDown.Value) == "line";
            if isLine
                app.QuasiAnalysisXAxisDropDown.Enable = "on";
            else
                app.QuasiAnalysisXAxisDropDown.Enable = "off";
            end
        end

        function setAnalysisDropDownCatalog(~, component, catalog, preferred)
            assert(~isempty(catalog), "FSAE:App:EmptyAnalysisCatalog", ...
                "当前结果没有可用的分析字段。");
            current = string(component.Value);
            component.ItemsData = {};
            component.Items = cellstr(catalog.Label);
            component.ItemsData = cellstr(catalog.Path);
            if ismember(current, catalog.Path)
                component.Value = char(current);
            elseif ismember(string(preferred), catalog.Path)
                component.Value = char(string(preferred));
            else
                component.Value = char(catalog.Path(1));
            end
        end

        function rows = analysisPlotSummary(~, plotInfo)
            if plotInfo.Format == "line"
                formatName = "折线图";
                xName = plotInfo.XParameter;
            else
                formatName = "赛道图";
                xName = "Global X / Global Y";
            end
            rows = { ...
                '绘图格式', char(formatName); ...
                'X 轴', char(xName); ...
                '分析参数', char(plotInfo.Parameter); ...
                '通道', char(strjoin(string(plotInfo.ChannelNames), ", ")); ...
                '图页数', sprintf('%d', plotInfo.AxesCount); ...
                '有效样本数', char(strjoin(string(plotInfo.SampleCounts), ", ")); ...
                '最小值', fsaeApp.ResultSupport.numberText(plotInfo.Minimum, plotInfo.Unit); ...
                '最大值', fsaeApp.ResultSupport.numberText(plotInfo.Maximum, plotInfo.Unit)};
        end

        function showAnalysisFailure(app, tabGroup, titleText, message, module)
            delete(tabGroup.Children);
            tab = uitab(tabGroup, "Title", "错误");
            errorGrid = uigridlayout(tab, [1, 1]);
            errorGrid.RowHeight = {'1x'};
            errorGrid.ColumnWidth = {'1x'};
            errorGrid.Padding = [8, 8, 8, 8];
            axesHandle = uiaxes(errorGrid);
            title(axesHandle, titleText);
            axis(axesHandle, "off");
            rows = {'状态', '分析失败'; '原因', char(message)};
            if module == "time"
                app.AnalysisAxes = axesHandle;
                app.AnalysisSummaryTable = struct("Data", {rows});
                app.AnalysisStatusLabel.Text = char("分析失败：" + string(message));
            else
                app.QuasiAnalysisAxes = axesHandle;
                app.QuasiAnalysisSummaryTable = struct("Data", {rows});
                app.QuasiAnalysisStatusLabel.Text = char( ...
                    "分析失败：" + string(message));
            end
        end

        function renderQuasiAnalysis(app)
            if isempty(fieldnames(app.CurrentQuasiResult))
                uialert(app.UIFigure, "请先加载一个准静态圈速结果。", ...
                    "没有结果");
                return
            end
            parameter = string(app.QuasiAnalysisDropDown.Value);
            try
                [app.QuasiAnalysisAxes, plotInfo] = ...
                    renderRacecarAnalysisTabs(app.QuasiAnalysisTabGroup, ...
                    app.CurrentQuasiResult, "quasi_static", ...
                    string(app.QuasiAnalysisPlotTypeDropDown.Value), ...
                    string(app.QuasiAnalysisXAxisDropDown.Value), parameter, ...
                    ComparisonResult = app.QuasiComparisonResult, ...
                    ResultLabels = fsaeApp.Analysis.analysisResultLabels(app, "quasi_static"));
                if isfield(plotInfo, "IsComparison") && plotInfo.IsComparison
                    app.QuasiAnalysisSummaryTable = plotInfo.SummaryTable;
                else
                    app.QuasiAnalysisSummaryTable = struct("Data", {fsaeApp.Analysis.analysisPlotSummary(app, plotInfo)});
                end
                app.QuasiAnalysisStatusLabel.Text = char( ...
                    "已在界面绘制：" + plotInfo.DisplayName + fsaeApp.Analysis.comparisonStatus(app, plotInfo));
                fsaeApp.ResultSupport.appendQuasiLog(app, "界面分析完成：" + parameter);
            catch exception
                fsaeApp.Analysis.showAnalysisFailure(app, app.QuasiAnalysisTabGroup, ...
                    "准静态分析字段不可用", exception.message, "quasi");
                uialert(app.UIFigure, exception.message, "准静态分析失败");
            end
        end
    end
end
