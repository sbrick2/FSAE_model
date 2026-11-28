classdef (Hidden, Sealed) ResultSupport
    %RESULTSUPPORT 结果字段读取、摘要格式化与界面日志。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function appendQuasiLog(app, message)
            timestamp = string(datetime("now", "Format", "HH:mm:ss"));
            newLine = char("[" + timestamp + "] " + string(message));
            values = app.QuasiLogTextArea.Value;
            if ischar(values)
                values = {values};
            end
            app.QuasiLogTextArea.Value = [values; {newLine}];
            drawnow limitrate;
        end

        function appendLog(app, message)
            timestamp = string(datetime("now", "Format", "HH:mm:ss"));
            newLine = char("[" + timestamp + "] " + string(message));
            values = app.LogTextArea.Value;
            if ischar(values)
                values = {values};
            end
            app.LogTextArea.Value = [values; {newLine}];
            drawnow limitrate;
        end

        function value = nestedValue(data, path, defaultValue)
            value = data;
            parts = split(string(path), ".");
            for index = 1:numel(parts)
                if ~isstruct(value) || ~isscalar(value) || ...
                        ~isfield(value, parts(index))
                    value = defaultValue;
                    return
                end
                value = value.(parts(index));
            end
        end

        function name = trackDisplayName(trackName)
            name = string(trackName);
            name(lower(name) == "autocross") = "HeFei";
        end

        function name = resultFileTrackName(filePath, eventName, variableName)
            name = fsaeApp.ResultSupport.trackDisplayName(eventName);
            [~, stem] = fileparts(filePath);
            token = regexp(char(stem), ...
                '^(?:TimeDomain|QuasiStatic)-(.+)-\d{8}_\d{6}_\d{3}$', ...
                'tokens', 'once');
            if ~isempty(token)
                name = fsaeApp.ResultSupport.trackDisplayName(token{1});
                return
            end
            % Legacy filenames omit the track; read their saved metadata.
            try
                saved = load(filePath, variableName);
                if isfield(saved, variableName)
                    name = fsaeApp.ResultSupport.resultTrackName( ...
                        saved.(variableName), eventName);
                end
            catch
                % Keep the folder-based fallback if the result is unreadable.
            end
        end

        function name = resultTrackName(result, eventName)
            name = fsaeApp.ResultSupport.trackDisplayName(eventName);
            paths = ["Track.Name", "Config.Track.Name", "Meta.Replay.Track.Name"];
            for path = paths
                candidate = fsaeApp.ResultSupport.nestedValue(result, path, "");
                if (ischar(candidate) || isstring(candidate)) && ...
                        isscalar(string(candidate)) && strlength(string(candidate)) > 0
                    name = fsaeApp.ResultSupport.trackDisplayName(candidate);
                    return
                end
            end
        end

        function name = resultDriverModel(result, defaultValue)
            name = string(defaultValue);
            paths = ["Meta.SpeedControlMode", "Config.Driver.Model", ...
                "Meta.Replay.Driver.Model"];
            for path = paths
                candidate = fsaeApp.ResultSupport.nestedValue(result, path, "");
                if (ischar(candidate) || isstring(candidate)) && ...
                        isscalar(string(candidate)) && strlength(strtrim(string(candidate))) > 0
                    name = strtrim(string(candidate));
                    switch lower(name)
                        case "adaptive_autocross"
                            name = "NMPC";
                        case "ltv_mpc"
                            name = "LTV-MPC";
                        case "reference_speed"
                            name = "Stanley-PI";
                    end
                    return
                end
            end
        end

        function rows = eventTimingRows(eventName, eventTime, timing)
            if lower(string(eventName)) == "braking"
                rows = {
                    '加速时间', fsaeApp.ResultSupport.numberText( ...
                        fsaeApp.ResultSupport.nestedValue(timing, "Metadata.AccelerationTime", NaN), 's');
                    '制动时间', fsaeApp.ResultSupport.numberText(eventTime, 's');
                    '制动距离', fsaeApp.ResultSupport.numberText( ...
                        fsaeApp.ResultSupport.nestedValue(timing, "Distance", NaN), 'm')};
            elseif any(lower(string(eventName)) == ["skidpad", "figureeight", "八字绕环"])
                rows = {
                    '单圈平均时长', fsaeApp.ResultSupport.numberText(eventTime, 's');
                    '右侧第二圈时长', fsaeApp.ResultSupport.numberText( ...
                        fsaeApp.ResultSupport.nestedValue(timing, "RightTimedLap", NaN), 's');
                    '左侧第二圈时长', fsaeApp.ResultSupport.numberText( ...
                        fsaeApp.ResultSupport.nestedValue(timing, "LeftTimedLap", NaN), 's')};
            else
                rows = {'赛事时间', fsaeApp.ResultSupport.numberText(eventTime, 's')};
            end
        end

        function [maximumAx, maximumAy, maximumAcceleration] = accelerationPeaks(ax, ay)
            maximumAx = fsaeApp.ResultSupport.maximumFinite(abs(ax));
            maximumAy = fsaeApp.ResultSupport.maximumFinite(abs(ay));
            maximumAcceleration = NaN;
            if ~isempty(ax) && ~isempty(ay) && numel(ax) == numel(ay)
                maximumAcceleration = fsaeApp.ResultSupport.maximumFinite( ...
                    hypot(double(ax(:)), double(ay(:))));
            end
        end

        function textValue = resultFlagText(varargin)
            flags = NaN(1, nargin);
            for index = 1:nargin
                value = varargin{index};
                if (islogical(value) || isnumeric(value)) && ...
                        isscalar(value) && isfinite(value) && any(value == [0, 1])
                    flags(index) = double(value);
                end
            end
            if any(flags == 0)
                textValue = '否';
            elseif all(flags == 1)
                textValue = '是';
            else
                textValue = '—';
            end
        end

        function textValue = failureReasonText(result, resultType)
            if resultType == "quasi_static"
                paths = ["SpeedProfile.FailureReason", "EventMetric.FailureReason"];
            else
                paths = ["Metrics.EventTiming.FailureReason", "Meta.TimeIssue", ...
                    "Meta.AdaptiveQualificationFailedChecks", ...
                    "Meta.ReferenceQualificationFailedChecks"];
            end
            reasons = strings(0, 1);
            for path = paths
                candidate = string(fsaeApp.ResultSupport.nestedValue(result, path, ""));
                reasons = [reasons; candidate(:)]; %#ok<AGROW>
            end
            reasons = unique(reasons(strlength(reasons) > 0), "stable");
            textValue = '—';
            if ~isempty(reasons)
                textValue = char(strjoin(reasons, "；"));
            end
        end

        function data = emptySummaryData()
            data = {
                '状态', '尚未加载结果';
                '提示', '请在历史结果页选择结果'};
        end

        function data = emptyQuasiSummaryData()
            data = {
                '状态', '尚未加载准静态结果';
                '提示', '运行单次圈速或从历史结果中加载'};
        end

        function data = emptyAnalysisSummaryData()
            data = {
                '状态', '尚未绘制分析';
                '提示', '选择分析类型并点击绘制'};
        end

        function value = metaValue(result, fieldName, defaultValue)
            value = defaultValue;
            if isfield(result, "Meta") && ...
                    isfield(result.Meta, fieldName)
                value = result.Meta.(fieldName);
            end
        end

        function value = metricValue(result, fieldName)
            value = NaN;
            if isfield(result, "Metrics") && ...
                    isfield(result.Metrics, fieldName)
                candidate = result.Metrics.(fieldName);
                if isnumeric(candidate) && isscalar(candidate)
                    value = double(candidate);
                end
            end
        end

        function value = maximumFinite(data)
            value = NaN;
            if isempty(data)
                return
            end
            finiteData = double(data(isfinite(data)));
            if ~isempty(finiteData)
                value = max(finiteData);
            end
        end

        function value = minimumFinite(data)
            value = NaN;
            if isempty(data)
                return
            end
            finiteData = double(data(isfinite(data)));
            if ~isempty(finiteData)
                value = min(finiteData);
            end
        end

        function textValue = numberText(value, unit)
            if ~isscalar(value) || ~isfinite(value)
                textValue = '—';
            else
                textValue = sprintf('%.6g %s', value, unit);
            end
        end

        function textValue = logicalText(value)
            if islogical(value) && isscalar(value) && value
                textValue = '是';
            else
                textValue = '否';
            end
        end
    end
end
