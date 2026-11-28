classdef (Hidden, Sealed) TimeDomainResults
    %TIMEDOMAINRESULTS 时域结果索引、加载、摘要及轨迹预览。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function loadResult(app, filePath)
            %LOADRESULT 加载结果并刷新摘要和轨迹页。
            assert(isempty(app.RaceReplayApp) || ~isvalid(app.RaceReplayApp) || ...
                ~ismember(app.RaceReplayApp.State, ["Exporting", "Closing"]), ...
                "FSAE:App:ReplayBusy", "请先完成或取消视频导出，再切换结果。");
            filePath = string(filePath);
            [result, resolvedPath] = loadLapSimulationResult(filePath);
            if ~isempty(fieldnames(app.ComparisonResult))
                listRacecarComparisonCatalog(result, app.ComparisonResult, "time_domain");
            end
            app.CurrentResult = result;
            app.CurrentResultFile = resolvedPath;
            fsaeApp.TimeDomainResults.updateTrackSummary(app, result, resolvedPath);
            fsaeApp.TimeDomainResults.updateTrackPreview(app, result);
            fsaeApp.Analysis.updateTimeAnalysisCatalog(app, result);
            fsaeApp.Analysis.refreshAnalysisResultSelectors(app, "time_domain");
            app.StatusLabel.Text = char("已加载：" + resolvedPath);
            fsaeApp.ResultSupport.appendLog(app, "加载结果：" + resolvedPath);
            if (~isempty(app.RaceReplayApp) && isvalid(app.RaceReplayApp)) || ...
                    app.ModuleTabGroup.SelectedTab == app.RaceReplayTab
                fsaeApp.Integrations.updateRaceReplay(app, true);
            end
        end

        function refreshResults(app)
            %REFRESHRESULTS 重新扫描已保存的圈速结果。
            inventory = fsaeApp.TimeDomainResults.buildResultInventory(app);
            app.ResultFiles = inventory.ResultFile;
            app.ResultsTable.Data = inventory(:, ["Track", "Run", ...
                "Modified", "EventTime_s", "LapTime_s", "Status"]);
            fsaeApp.Analysis.refreshAnalysisResultSelectors(app, "time_domain");
            if isempty(app.ResultFiles)
                app.SelectedResultIndex = NaN;
                app.StatusLabel.Text = '未找到已保存的圈速结果';
            else
                app.SelectedResultIndex = 1;
                app.StatusLabel.Text = char(sprintf( ...
                    '就绪：发现 %d 个圈速结果', numel(app.ResultFiles)));
            end
        end

        function setResultLoadBusyState(app, moduleName, isBusy)
            if isBusy
                state = "off";
                pointer = "watch";
            else
                state = "on";
                pointer = "arrow";
            end
            if moduleName == "quasi"
                app.QuasiLoadButton.Enable = state;
                app.QuasiResultsTable.Enable = state;
            else
                app.LoadButton.Enable = state;
                app.BrowseButton.Enable = state;
                app.OpenFolderButton.Enable = state;
                app.ResultsTable.Enable = state;
            end
            if ~isempty(app.UIFigure) && isvalid(app.UIFigure)
                app.UIFigure.Pointer = pointer;
            end
            drawnow;
        end

        function inventory = buildResultInventory(app)
            resultRoot = fullfile(app.ProjectRoot, "results", ...
                "time_domain_closed_loop");
            files = findLapSimulationResultFiles(resultRoot);
            if isempty(files)
                inventory = table( ...
                    strings(0, 1), strings(0, 1), strings(0, 1), ...
                    zeros(0, 1), zeros(0, 1), strings(0, 1), ...
                    strings(0, 1), ...
                    'VariableNames', {'Track', 'Run', 'Modified', ...
                    'EventTime_s', 'LapTime_s', 'Status', 'ResultFile'});
                return
            end

            [~, order] = sort([files.datenum], "descend");
            files = files(order);
            count = numel(files);
            trackNames = strings(count, 1);
            runNames = strings(count, 1);
            modified = strings(count, 1);
            eventTimes = NaN(count, 1);
            lapTimes = NaN(count, 1);
            statuses = repmat("—", count, 1);
            resultPaths = strings(count, 1);

            for index = 1:count
                resultPaths(index) = string(fullfile( ...
                    files(index).folder, files(index).name));
                relativeFolder = erase(string(files(index).folder), ...
                    string(resultRoot) + filesep);
                parts = split(relativeFolder, filesep);
                trackNames(index) = fsaeApp.ResultSupport.resultFileTrackName(...
                    resultPaths(index), parts(1), "result");
                runNames(index) = parts(end);
                timestamp = datetime(files(index).datenum, ...
                    "ConvertFrom", "datenum", ...
                    "Format", "yyyy-MM-dd HH:mm:ss");
                modified(index) = string(timestamp);
                summaryPath = fullfile(files(index).folder, ...
                    "simulation_summary.json");
                [eventTime, lapTime, status] = ...
                    fsaeApp.TimeDomainResults.readResultSummary(app, summaryPath);
                eventTimes(index) = eventTime;
                lapTimes(index) = lapTime;
                statuses(index) = status;
            end

            inventory = table(trackNames, runNames, modified, eventTimes, ...
                lapTimes, statuses, resultPaths, ...
                'VariableNames', {'Track', 'Run', 'Modified', ...
                'EventTime_s', 'LapTime_s', 'Status', 'ResultFile'});
        end

        function [eventTime, lapTime, status] = ...
                readResultSummary(~, summaryPath)
            eventTime = NaN;
            lapTime = NaN;
            status = "—";
            if ~isfile(summaryPath)
                return
            end
            try
                summary = jsondecode(fileread(summaryPath));
                if isfield(summary, "Metrics")
                    if isfield(summary.Metrics, "EventTime")
                        candidate = summary.Metrics.EventTime;
                        if isnumeric(candidate) && isscalar(candidate)
                            eventTime = double(candidate);
                        end
                    end
                    if isfield(summary.Metrics, "LapTime")
                        candidate = summary.Metrics.LapTime;
                        if isnumeric(candidate) && isscalar(candidate)
                            lapTime = double(candidate);
                        end
                    end
                end
                if isfield(summary, "Valid") && ...
                        islogical(summary.Valid) && isscalar(summary.Valid)
                    if logical(summary.Valid)
                        status = "PASS";
                    else
                        status = "FAIL";
                    end
                end
            catch
                status = "JSON error";
            end
        end

        function selectResultRow(app, event)
            if isempty(event.Indices)
                return
            end
            app.SelectedResultIndex = event.Indices(1, 1);
        end

        function loadSelectedResult(app)
            if isempty(app.ResultFiles) || ...
                    ~isfinite(app.SelectedResultIndex)
                uialert(app.UIFigure, "请先选择一个结果。", "未选择结果");
                return
            end
            filePath = app.ResultFiles(app.SelectedResultIndex);
            startedAt = tic;
            fsaeApp.TimeDomainResults.setResultLoadBusyState(app, "time", true);
            loadCleanup = onCleanup(@() ...
                fsaeApp.TimeDomainResults.setResultLoadBusyState(app, "time", false));
            app.StatusLabel.Text = '正在读取时域结果，请稍候…';
            fsaeApp.ResultSupport.appendLog(app, "开始读取结果：" + filePath);
            drawnow;
            try
                app.loadResult(filePath);
                app.TabGroup.SelectedTab = app.TrackTab;
                elapsed = toc(startedAt);
                app.StatusLabel.Text = char(sprintf( ...
                    '已加载（%.1f s）：%s', elapsed, filePath));
                fsaeApp.ResultSupport.appendLog(app, sprintf( ...
                    '结果打开完成（%.1f s）。', elapsed));
            catch exception
                app.StatusLabel.Text = char("加载失败：" + ...
                    string(exception.message));
                fsaeApp.ResultSupport.appendLog(app, "加载失败：" + string(exception.message));
                clear loadCleanup
                uialert(app.UIFigure, exception.message, "加载结果失败");
                return
            end
            clear loadCleanup
        end

        function browseResult(app)
            startFolder = fullfile(app.ProjectRoot, "results", ...
                "time_domain_closed_loop");
            [fileName, folderName] = uigetfile( ...
                {'*.mat', 'MATLAB result (*.mat)'}, ...
                '选择圈速仿真结果 MAT 文件', startFolder);
            if isequal(fileName, 0)
                return
            end
            filePath = string(fullfile(folderName, fileName));
            startedAt = tic;
            fsaeApp.TimeDomainResults.setResultLoadBusyState(app, "time", true);
            loadCleanup = onCleanup(@() ...
                fsaeApp.TimeDomainResults.setResultLoadBusyState(app, "time", false));
            app.StatusLabel.Text = '正在读取时域结果，请稍候…';
            fsaeApp.ResultSupport.appendLog(app, "开始读取结果：" + filePath);
            drawnow;
            try
                app.loadResult(filePath);
                app.TabGroup.SelectedTab = app.TrackTab;
                elapsed = toc(startedAt);
                app.StatusLabel.Text = char(sprintf( ...
                    '已加载（%.1f s）：%s', elapsed, filePath));
                fsaeApp.ResultSupport.appendLog(app, sprintf( ...
                    '结果打开完成（%.1f s）。', elapsed));
            catch exception
                app.StatusLabel.Text = char("加载失败：" + ...
                    string(exception.message));
                fsaeApp.ResultSupport.appendLog(app, "加载失败：" + string(exception.message));
                clear loadCleanup
                uialert(app.UIFigure, exception.message, "加载结果失败");
                return
            end
            clear loadCleanup
        end

        function openResultFolder(app)
            filePath = fsaeApp.TimeDomainResults.selectedOrCurrentResultFile(app);
            if strlength(filePath) == 0
                uialert(app.UIFigure, "请先选择或加载一个结果。", ...
                    "没有结果");
                return
            end
            winopen(char(fileparts(filePath)));
        end

        function filePath = selectedOrCurrentResultFile(app)
            filePath = app.CurrentResultFile;
            if strlength(filePath) == 0 && ~isempty(app.ResultFiles) && ...
                    isfinite(app.SelectedResultIndex)
                filePath = app.ResultFiles(app.SelectedResultIndex);
            end
        end

        function updateTrackSummary(app, result, filePath)
            eventName = fsaeApp.ResultSupport.metaValue(result, "Event", "unknown");
            valid = fsaeApp.ResultSupport.metaValue(result, "Valid", NaN);
            completed = fsaeApp.ResultSupport.metaValue(result, "Completed", NaN);
            eventTime = fsaeApp.ResultSupport.metricValue(result, "EventTime");
            if ~isfinite(eventTime) && numel(result.Time) >= 2
                eventTime = double(result.Time(end) - result.Time(1));
            end
            lapTime = fsaeApp.ResultSupport.metricValue(result, "LapTime");
            timing = fsaeApp.ResultSupport.nestedValue(result, "Metrics.EventTiming", struct);
            timedTime = fsaeApp.ResultSupport.nestedValue(timing, "Time", NaN);
            if isfield(timing, "Time") && isnumeric(timedTime) && isscalar(timedTime)
                lapTime = double(timedTime);
            end
            maximumSpeed = fsaeApp.ResultSupport.maximumFinite(...
                fsaeApp.ResultSupport.nestedValue(result, "Vehicle.Speed", []));
            if ~isfinite(maximumSpeed)
                maximumSpeed = fsaeApp.ResultSupport.metricValue(result, "MaximumSpeed");
            end
            [maximumAx, maximumAy, signalAcceleration] = ...
                fsaeApp.ResultSupport.accelerationPeaks(...
                    fsaeApp.ResultSupport.nestedValue(result, "Vehicle.Ax", []), ...
                    fsaeApp.ResultSupport.nestedValue(result, "Vehicle.Ay", []));
            if ~isfinite(maximumAx)
                maximumAx = fsaeApp.ResultSupport.metricValue(result, "MaximumLongitudinalAcceleration");
            end
            if ~isfinite(maximumAy)
                maximumAy = fsaeApp.ResultSupport.metricValue(result, "MaximumLateralAcceleration");
            end
            maximumAcceleration = fsaeApp.ResultSupport.metricValue(...
                result, "MaximumAcceleration");
            if ~isfinite(maximumAcceleration)
                maximumAcceleration = signalAcceleration;
            end
            minimumClearance = fsaeApp.ResultSupport.metricValue(...
                result, "MinimumVehicleEnvelopeClearance");
            maximumViolation = fsaeApp.ResultSupport.metricValue(...
                result, "MaximumVehicleEnvelopeViolation");
            missingCount = numel(fsaeApp.ResultSupport.metaValue(...
                result, "MissingSignals", strings(0, 1)));

            data = {
                '赛事', char(string(eventName));
                '赛道', char(fsaeApp.ResultSupport.resultTrackName(result, eventName));
                '驾驶员模型', char(fsaeApp.ResultSupport.resultDriverModel(result, "—"));
                '结果有效', fsaeApp.ResultSupport.resultFlagText(valid);
                '完成赛项', fsaeApp.ResultSupport.resultFlagText(completed);
                '用户中止', fsaeApp.ResultSupport.resultFlagText(...
                    fsaeApp.ResultSupport.metaValue(result, "UserAborted", NaN));
                '计时有效', fsaeApp.ResultSupport.resultFlagText(...
                    fsaeApp.ResultSupport.nestedValue(timing, "IsValid", NaN));
                '总时长', fsaeApp.ResultSupport.numberText(eventTime, 's')};
            data = [data; fsaeApp.ResultSupport.eventTimingRows(eventName, lapTime, timing); {
                '最高速度', fsaeApp.ResultSupport.numberText(maximumSpeed, 'm/s');
                '纵向加速度峰值', fsaeApp.ResultSupport.numberText(maximumAx, 'm/s^2');
                '横向加速度峰值', fsaeApp.ResultSupport.numberText(maximumAy, 'm/s^2');
                '最大合加速度', fsaeApp.ResultSupport.numberText(maximumAcceleration, 'm/s^2');
                '最小车辆包络净空', fsaeApp.ResultSupport.numberText(minimumClearance, 'm');
                '最大车辆包络越界', fsaeApp.ResultSupport.numberText(maximumViolation, 'm');
                '缺失信号数', sprintf('%d', missingCount);
                '无效原因', fsaeApp.ResultSupport.failureReasonText(result, "time_domain");
                '结果文件', char(filePath)}];
            app.TrackSummaryTable.Data = data;
        end

        function updateTrackPreview(app, result)
            colorbar(app.TrackAxes, "off");
            cla(app.TrackAxes);
            if ~isfield(result, "Vehicle") || ...
                    isempty(result.Vehicle.X) || isempty(result.Vehicle.Y)
                title(app.TrackAxes, "结果中没有车辆轨迹");
                return
            end

            x = double(result.Vehicle.X(:));
            y = double(result.Vehicle.Y(:));
            count = min(numel(x), numel(y));
            x = x(1:count);
            y = y(1:count);
            valid = isfinite(x) & isfinite(y);
            speed = [];
            if isfield(result.Vehicle, "Speed") && ...
                    numel(result.Vehicle.Speed) >= count
                speed = double(result.Vehicle.Speed(1:count));
                speed = speed(:);
                valid = valid & isfinite(speed);
            end

            hold(app.TrackAxes, "on");
            if isempty(speed)
                plot(app.TrackAxes, x(valid), y(valid), ...
                    "LineWidth", 1.4, "Color", [0.00, 0.42, 0.72]);
            else
                scatter(app.TrackAxes, x(valid), y(valid), 14, ...
                    speed(valid), "filled");
                speedColorbar = colorbar(app.TrackAxes);
                speedColorbar.Label.String = "Speed (m/s)";
            end
            first = find(valid, 1, "first");
            last = find(valid, 1, "last");
            if ~isempty(first)
                isTrackClosed = false;
                if isfield(result, "Track") && isfield(result.Track, "IsClosed") && ...
                        isscalar(result.Track.IsClosed) && logical(result.Track.IsClosed)
                    isTrackClosed = true;
                elseif isfield(result, "Meta") && isfield(result.Meta, "TrackIsClosed") && ...
                        isscalar(result.Meta.TrackIsClosed) && logical(result.Meta.TrackIsClosed)
                    isTrackClosed = true;
                elseif isprop(app, "CurrentScenario") && isstruct(app.CurrentScenario) && ...
                        isfield(app.CurrentScenario, "Track") && ...
                        isfield(app.CurrentScenario.Track, "IsClosed") && ...
                        isscalar(app.CurrentScenario.Track.IsClosed) && ...
                        logical(app.CurrentScenario.Track.IsClosed)
                    isTrackClosed = true;
                end

                if isTrackClosed
                    startX = x(first);
                    startY = y(first);
                    if isfield(result, "Track") && isfield(result.Track, "X") && ...
                            isfield(result.Track, "Y") && ~isempty(result.Track.X)
                        startX = double(result.Track.X(1));
                        startY = double(result.Track.Y(1));
                    elseif isprop(app, "CurrentScenario") && isstruct(app.CurrentScenario) && ...
                            isfield(app.CurrentScenario, "Track") && ...
                            isfield(app.CurrentScenario.Track, "X") && ...
                            isfield(app.CurrentScenario.Track, "Y") && ...
                            ~isempty(app.CurrentScenario.Track.X)
                        startX = double(app.CurrentScenario.Track.X(1));
                        startY = double(app.CurrentScenario.Track.Y(1));
                    end
                    plot(app.TrackAxes, startX, startY, 'o', ...
                        "MarkerSize", 7, ...
                        "MarkerFaceColor", [0.00, 0.65, 0.20], ...
                        "MarkerEdgeColor", [0.00, 0.35, 0.10]);
                    plot(app.TrackAxes, startX, startY, 's', ...
                        "MarkerSize", 10, ...
                        "MarkerFaceColor", "none", ...
                        "MarkerEdgeColor", [0.45, 0.00, 0.00], ...
                        "LineWidth", 1.5);
                else
                    plot(app.TrackAxes, x(first), y(first), 'o', ...
                        "MarkerFaceColor", [0.00, 0.65, 0.20], ...
                        "MarkerEdgeColor", [0.00, 0.35, 0.10]);
                    plot(app.TrackAxes, x(last), y(last), 's', ...
                        "MarkerFaceColor", [0.85, 0.10, 0.10], ...
                        "MarkerEdgeColor", [0.45, 0.00, 0.00]);
                end
            end
            hold(app.TrackAxes, "off");
            axis(app.TrackAxes, "equal");
            grid(app.TrackAxes, "on");
            box(app.TrackAxes, "on");
            xlabel(app.TrackAxes, "Global X (m)");
            ylabel(app.TrackAxes, "Global Y (m)");
            title(app.TrackAxes, "车辆轨迹");
        end
    end
end
