classdef (Hidden, Sealed) QuasiStaticResults
    %QUASISTATICRESULTS 准静态结果索引、加载、摘要及赛道预览。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function loadQuasiStaticResult(app, filePath)
            %LOADQUASISTATICRESULT 加载准静态圈速结果并刷新模块。
            filePath = string(filePath);
            loaded = load(filePath, "quasiStaticResult");
            assert(isfield(loaded, "quasiStaticResult") && ...
                isstruct(loaded.quasiStaticResult), ...
                "FSAE:App:QuasiStaticResult", ...
                "MAT 文件不包含 quasiStaticResult：%s", filePath);
            if ~isempty(fieldnames(app.QuasiComparisonResult))
                listRacecarComparisonCatalog(loaded.quasiStaticResult, ...
                    app.QuasiComparisonResult, "quasi_static");
            end
            app.CurrentQuasiResult = loaded.quasiStaticResult;
            app.CurrentQuasiResultFile = filePath;
            fsaeApp.QuasiStaticResults.updateQuasiStaticResult(app, loaded.quasiStaticResult, filePath);
            fsaeApp.Analysis.updateQuasiAnalysisCatalog(app, loaded.quasiStaticResult);
            fsaeApp.Analysis.refreshAnalysisResultSelectors(app, "quasi_static");
            app.QuasiStatusLabel.Text = char("已加载：" + filePath);
            fsaeApp.ResultSupport.appendQuasiLog(app, "加载结果：" + filePath);
        end

        function refreshQuasiStaticResults(app)
            %REFRESHQUASISTATICRESULTS 重新扫描准静态单次圈速结果。
            inventory = fsaeApp.QuasiStaticResults.buildQuasiStaticResultInventory(app);
            app.QuasiResultFiles = inventory.ResultFile;
            app.QuasiResultsTable.Data = inventory(:, ...
                ["Track", "Run", "Modified"]);
            fsaeApp.Analysis.refreshAnalysisResultSelectors(app, "quasi_static");
            if isempty(app.QuasiResultFiles)
                app.QuasiSelectedResultIndex = NaN;
                app.QuasiStatusLabel.Text = '未找到准静态单次圈速结果';
            else
                app.QuasiSelectedResultIndex = 1;
                app.QuasiStatusLabel.Text = char(sprintf( ...
                    '就绪：发现 %d 个准静态圈速结果', ...
                    numel(app.QuasiResultFiles)));
            end
        end

        function inventory = buildQuasiStaticResultInventory(app)
            resultRoot = fullfile(app.ProjectRoot, "results", ...
                "quasi_static", "lap_time");
            files = dir(fullfile(resultRoot, "**", "*.mat"));
            trackNames = strings(0, 1);
            runNames = strings(0, 1);
            modified = strings(0, 1);
            resultPaths = strings(0, 1);
            dates = zeros(0, 1);
            for index = 1:numel(files)
                filePath = string(fullfile(files(index).folder, ...
                    files(index).name));
                try
                    variables = whos("-file", char(filePath));
                catch
                    continue
                end
                if ~any(string({variables.name}) == "quasiStaticResult")
                    continue
                end
                relativeFolder = erase(string(files(index).folder), ...
                    string(resultRoot) + filesep);
                parts = split(relativeFolder, filesep);
                trackNames(end + 1, 1) = fsaeApp.ResultSupport.resultFileTrackName(...
                    filePath, parts(1), "quasiStaticResult"); %#ok<AGROW>
                [~, runName] = fileparts(filePath);
                runNames(end + 1, 1) = string(runName); %#ok<AGROW>
                timestamp = datetime(files(index).datenum, ...
                    "ConvertFrom", "datenum", ...
                    "Format", "yyyy-MM-dd HH:mm:ss");
                modified(end + 1, 1) = string(timestamp); %#ok<AGROW>
                resultPaths(end + 1, 1) = filePath; %#ok<AGROW>
                dates(end + 1, 1) = files(index).datenum; %#ok<AGROW>
            end
            [~, order] = sort(dates, "descend");
            inventory = table(trackNames(order), runNames(order), ...
                modified(order), resultPaths(order), ...
                'VariableNames', {'Track', 'Run', 'Modified', 'ResultFile'});
        end

        function selectQuasiStaticResultRow(app, event)
            if isempty(event.Indices)
                return
            end
            app.QuasiSelectedResultIndex = event.Indices(1, 1);
        end

        function loadSelectedQuasiStaticResult(app)
            if isempty(app.QuasiResultFiles) || ...
                    ~isfinite(app.QuasiSelectedResultIndex)
                uialert(app.UIFigure, "请先选择一个准静态结果。", ...
                    "未选择结果");
                return
            end
            filePath = app.QuasiResultFiles( ...
                app.QuasiSelectedResultIndex);
            startedAt = tic;
            fsaeApp.TimeDomainResults.setResultLoadBusyState(app, "quasi", true);
            loadCleanup = onCleanup(@() ...
                fsaeApp.TimeDomainResults.setResultLoadBusyState(app, "quasi", false));
            app.QuasiStatusLabel.Text = '正在读取准静态结果，请稍候…';
            fsaeApp.ResultSupport.appendQuasiLog(app, "开始读取结果：" + filePath);
            drawnow;
            try
                app.loadQuasiStaticResult( ...
                    filePath);
                app.QuasiTabGroup.SelectedTab = app.QuasiTrackTab;
                elapsed = toc(startedAt);
                app.QuasiStatusLabel.Text = char(sprintf( ...
                    '已加载（%.1f s）：%s', elapsed, filePath));
                fsaeApp.ResultSupport.appendQuasiLog(app, sprintf( ...
                    '结果打开完成（%.1f s）。', elapsed));
            catch exception
                app.QuasiStatusLabel.Text = char("加载失败：" + ...
                    string(exception.message));
                fsaeApp.ResultSupport.appendQuasiLog(app, "加载失败：" + ...
                    string(exception.message));
                clear loadCleanup
                uialert(app.UIFigure, exception.message, "加载结果失败");
                return
            end
            clear loadCleanup
        end

        function updateQuasiStaticResult(app, result, filePath)
            eventName = "unknown";
            eventTime = NaN;
            fullCourseTime = NaN;
            eventDistance = NaN;
            trackLength = NaN;
            maximumSpeed = NaN;
            if isfield(result, "Event")
                eventName = string(result.Event);
            end
            if isfield(result, "EventMetric") && ...
                    isfield(result.EventMetric, "Time")
                eventTime = double(result.EventMetric.Time);
            end
            if isfield(result, "SpeedProfile")
                profile = result.SpeedProfile;
                if isfield(profile, "LapTime")
                    fullCourseTime = double(profile.LapTime);
                end
                if isfield(profile, "TrackLength")
                    trackLength = double(profile.TrackLength);
                end
                if isfield(profile, "Speed")
                    maximumSpeed = fsaeApp.ResultSupport.maximumFinite(profile.Speed);
                end
            end
            if isfield(result, "EventMetric") && ...
                    isfield(result.EventMetric, "Distance")
                eventDistance = double(result.EventMetric.Distance);
            end
            ggvSource = "";
            if isfield(result, "GGVSourceFile")
                ggvSource = string(result.GGVSourceFile);
            end
            profile = fsaeApp.ResultSupport.nestedValue(result, "SpeedProfile", struct);
            timing = fsaeApp.ResultSupport.nestedValue(result, "EventMetric", struct);
            ax = fsaeApp.ResultSupport.nestedValue(profile, "LongitudinalAcceleration", []);
            ay = fsaeApp.ResultSupport.nestedValue(profile, "LateralAcceleration", []);
            if isempty(ax)
                % Closed-course profiles may include an extra finish time.
                speed = fsaeApp.ResultSupport.nestedValue(profile, "Speed", []);
                time = fsaeApp.ResultSupport.nestedValue(profile, "Time", []);
                if numel(speed) >= 2 && numel(time) >= numel(speed)
                    time = double(time(1:numel(speed)));
                    if all(isfinite(time)) && all(diff(time) > 0)
                        ax = gradient(double(speed(:)), time(:));
                    end
                end
            end
            [maximumAx, maximumAy, maximumAcceleration] = ...
                fsaeApp.ResultSupport.accelerationPeaks(ax, ay);
            data = {
                '赛事', char(eventName);
                '赛道', char(fsaeApp.ResultSupport.resultTrackName(result, eventName));
                '驾驶员模型', char(fsaeApp.ResultSupport.resultDriverModel(result, "不适用（准静态）"));
                '结果有效', fsaeApp.ResultSupport.resultFlagText(...
                    fsaeApp.ResultSupport.nestedValue(profile, "IsValid", NaN), ...
                    fsaeApp.ResultSupport.nestedValue(timing, "IsValid", NaN));
                '计时有效', fsaeApp.ResultSupport.resultFlagText(...
                    fsaeApp.ResultSupport.nestedValue(timing, "IsValid", NaN));
                '总时长', fsaeApp.ResultSupport.numberText(fullCourseTime, 's')};
            data = [data; fsaeApp.ResultSupport.eventTimingRows(eventName, eventTime, timing); {
                '赛事距离', fsaeApp.ResultSupport.numberText(eventDistance, 'm');
                '赛道长度', fsaeApp.ResultSupport.numberText(trackLength, 'm');
                '最高速度', fsaeApp.ResultSupport.numberText(maximumSpeed, 'm/s');
                '纵向加速度峰值', fsaeApp.ResultSupport.numberText(maximumAx, 'm/s^2');
                '横向加速度峰值', fsaeApp.ResultSupport.numberText(maximumAy, 'm/s^2');
                '最大合加速度', fsaeApp.ResultSupport.numberText(maximumAcceleration, 'm/s^2');
                '无效原因', fsaeApp.ResultSupport.failureReasonText(result, "quasi_static");
                'GGV 来源', char(ggvSource);
                '结果文件', char(string(filePath))}];
            app.QuasiTrackSummaryTable.Data = data;
            fsaeApp.QuasiStaticResults.updateQuasiStaticTrackPreview(app, result);
        end

        function updateQuasiStaticTrackPreview(app, result)
            colorbar(app.QuasiTrackAxes, "off");
            cla(app.QuasiTrackAxes);
            if ~isfield(result, "Track") || ...
                    ~isfield(result.Track, "X") || ...
                    ~isfield(result.Track, "Y") || ...
                    ~isfield(result, "SpeedProfile") || ...
                    ~isfield(result.SpeedProfile, "Speed")
                title(app.QuasiTrackAxes, "结果中没有准静态轨迹");
                return
            end
            x = double(result.Track.X(:));
            y = double(result.Track.Y(:));
            speed = double(result.SpeedProfile.Speed(:));
            count = min([numel(x), numel(y), numel(speed)]);
            x = x(1:count);
            y = y(1:count);
            speed = speed(1:count);
            valid = isfinite(x) & isfinite(y) & isfinite(speed);
            scatter(app.QuasiTrackAxes, x(valid), y(valid), 16, ...
                speed(valid), "filled");
            speedColorbar = colorbar(app.QuasiTrackAxes);
            speedColorbar.Label.String = "Speed (m/s)";
            axis(app.QuasiTrackAxes, "equal");
            grid(app.QuasiTrackAxes, "on");
            box(app.QuasiTrackAxes, "on");
            xlabel(app.QuasiTrackAxes, "Global X (m)");
            ylabel(app.QuasiTrackAxes, "Global Y (m)");
            title(app.QuasiTrackAxes, "准静态速度分布");
        end

        function openQuasiStaticResultFolder(app)
            filePath = app.CurrentQuasiResultFile;
            if strlength(filePath) == 0 && ...
                    ~isempty(app.QuasiResultFiles) && ...
                    isfinite(app.QuasiSelectedResultIndex)
                filePath = app.QuasiResultFiles( ...
                    app.QuasiSelectedResultIndex);
            end
            if strlength(filePath) == 0
                uialert(app.UIFigure, "请先选择或加载一个准静态结果。", ...
                    "没有结果");
                return
            end
            winopen(char(fileparts(filePath)));
        end
    end
end
