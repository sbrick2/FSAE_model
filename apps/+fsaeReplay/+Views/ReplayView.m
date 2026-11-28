classdef ReplayView < handle
    %FSAERACEREPLAYAPP Synchronized race replay, wheel forces and motor telemetry.
    properties (SetAccess = private)
        UIFigure
        View
        PlayButton
        SpeedDropDown
        ViewDropDown
        SpanField
        ValuesCheckBox
        StatsCheckBox
        GGCheckBox
        MapCheckBox
        PedalCheckBox
        TimeSlider
        TimeLabel
        StatusLabel
        ExportButton
        PlaybackTimer
        ExportJob = []
    end
    properties (Dependent, SetAccess = private)
        Data
        LastFrame
        CurrentTime
        State
        PlaybackSpeed
    end
    properties (Access = private)
        ViewModel
        StateListeners = event.listener.empty
        RootGrid
        ContentHost
        ControlGrid
        TimelineGrid
        Rendering (1, 1) logical = false
        ExportCancelRequested (1, 1) logical = false
        PendingClose (1, 1) logical = false
        ProgressDialog
        ExportDialog
        WindowSize (1, 2) double = [1400, 850]
        Parent = []
        OwnsFigure (1, 1) logical = true
        ParentDestroyedListener = []
        ProjectRoot (1, 1) string = ""
        ExportPollTimer = []
        AsyncStatus (1, 1) string = ""
        AsyncProgressDialog = []
        AsyncProgressLabel = []
    end
    methods
        function app = ReplayView(viewModel, options)
            arguments
                viewModel (1, 1) fsaeReplay.ViewModels.ReplayViewModel
                options.Visible (1, 1) string {mustBeMember(options.Visible, ["on", "off"])} = "on"
                options.TrackFile (1, 1) string = ""
                options.Track (1, 1) struct = struct
                options.Snapshot (1, 1) struct = struct
                options.FrameRate (1, 1) double {mustBePositive, mustBeFinite} = 20
                options.WindowSize (1, 2) double {mustBePositive, mustBeFinite} = [1400, 850]
                options.Parent = []
                options.ProjectRoot (1, 1) string = ""
            end
            app.ViewModel = viewModel;
            app.WindowSize = options.WindowSize;
            app.Parent = options.Parent;
            app.OwnsFigure = isempty(options.Parent);
            app.ProjectRoot = options.ProjectRoot;
            try
                app.createComponents();
                app.PlaybackTimer = timer(Name = "FSAERaceReplay", ...
                    ExecutionMode = "fixedRate", BusyMode = "drop", ...
                    Period = max(0.02, 1 / options.FrameRate), ...
                    TimerFcn = @(~, ~) invokeIfValid(app, @(a) a.onTick()), ...
                    ErrorFcn = @(~, ~) invokeIfValid(app, @(a) a.pausePlayback()));
                app.StateListeners = [ ...
                    addlistener(viewModel, "LastFrame", "PostSet", @(~, ~) app.renderCurrentFrame()), ...
                    addlistener(viewModel, "State", "PostSet", @(~, ~) app.onPlaybackState()), ...
                    addlistener(viewModel, "Data", "PostSet", @(~, ~) app.replaceData()), ...
                    addlistener(viewModel, "PlaybackSpeed", "PostSet", ...
                        @(~, ~) set(app.SpeedDropDown, "Value", app.PlaybackSpeed))];
                app.updateFrame(app.Data.Time(1));
                app.initializeSceneLayout();
                if app.OwnsFigure
                    app.UIFigure.Visible = options.Visible;
                else
                    app.ParentDestroyedListener = addlistener(app.Parent, "ObjectBeingDestroyed", ...
                        @(~, ~) delete(app));
                end
            catch exception
                delete(app);
                rethrow(exception)
            end
        end

        function delete(app)
            if ~isempty(app.ViewModel) && isvalid(app.ViewModel)
                app.State = "Closing";
            end
            delete(app.StateListeners);
            app.StateListeners = event.listener.empty;
            if ~isempty(app.ExportPollTimer) && isvalid(app.ExportPollTimer)
                stop(app.ExportPollTimer);
                delete(app.ExportPollTimer);
            end
            if ~isempty(app.ExportJob) && isvalid(app.ExportJob), delete(app.ExportJob); end
            if ~isempty(app.AsyncProgressDialog) && isgraphics(app.AsyncProgressDialog)
                delete(app.AsyncProgressDialog);
            end
            if ~isempty(app.ParentDestroyedListener)
                delete(app.ParentDestroyedListener);
                app.ParentDestroyedListener = [];
            end
            if ~isempty(app.PlaybackTimer) && isvalid(app.PlaybackTimer)
                stop(app.PlaybackTimer);
                delete(app.PlaybackTimer);
            end
            if ~isempty(app.ExportDialog) && isgraphics(app.ExportDialog)
                delete(app.ExportDialog);
            end
            if ~isempty(app.ProgressDialog) && isvalid(app.ProgressDialog)
                delete(app.ProgressDialog);
            end
            if ~isempty(app.Parent) && isgraphics(app.Parent) && ...
                    isappdata(app.Parent, "FSAERaceReplayApp")
                try
                    if isequal(getappdata(app.Parent, "FSAERaceReplayApp"), app)
                        rmappdata(app.Parent, "FSAERaceReplayApp");
                    end
                catch
                end
            end
            if app.OwnsFigure && ~isempty(app.UIFigure) && isgraphics(app.UIFigure)
                app.UIFigure.CloseRequestFcn = [];
                delete(app.UIFigure);
            elseif ~isempty(app.RootGrid) && isgraphics(app.RootGrid) && app.RootGrid.BeingDeleted == "off"
                delete(app.RootGrid);
            end
            if ~isempty(app.ViewModel) && isvalid(app.ViewModel), delete(app.ViewModel); end
        end

        function loadResult(app, source)
            arguments
                app
                source
            end
            app.assertInteractive();
            app.ViewModel.loadResult(source);
        end

        function seek(app, time)
            arguments
                app
                time (1, 1) double {mustBeFinite}
            end
            app.assertInteractive();
            app.ViewModel.seek(time);
            drawnow limitrate
        end

        function step(app, direction)
            arguments
                app
                direction (1, 1) double {mustBeMember(direction, [-1, 1])}
            end
            app.assertInteractive();
            app.ViewModel.step(direction);
        end

        function play(app)
            app.assertInteractive();
            app.ViewModel.play();
        end

        function pausePlayback(app)
            app.ViewModel.pause();
            if ~isempty(app.PlaybackTimer) && isvalid(app.PlaybackTimer)
                stop(app.PlaybackTimer);
            end
            if ~isempty(app.PlayButton) && isvalid(app.PlayButton)
                app.PlayButton.Text = "播放";
            end
        end

        function setPlaybackSpeed(app, speed)
            arguments
                app
                speed (1, 1) double {mustBeMember(speed, [0.25, 0.5, 1, 2, 4])}
            end
            app.assertInteractive();
            app.ViewModel.setPlaybackSpeed(speed);
        end

        function setView(app, value)
            arguments
                app
                value (1, 1) string {mustBeMember(value, ["north", "heading", "overview"])}
            end
            app.assertInteractive();
            app.ViewDropDown.Value = char(value);
            app.updateFrame(app.CurrentTime);
            drawnow limitrate
        end

        function report = exportVideo(app, filePath, options)
            arguments
                app
                filePath (1, 1) string
                options.FrameRate (1, 1) double {mustBePositive} = 30
                options.Resolution (1, 2) double = [1920, 1080]
                options.TimeRange (1, 2) double = [NaN, NaN]
                options.Speed (1, 1) double {mustBePositive} = 1
                options.Overwrite (1, 1) logical = false
                options.ShowProgress (1, 1) logical = true
                options.Renderer (1, 1) string {mustBeMember(options.Renderer, ["graphics", "ui"])} = "graphics"
                options.Encoder (1, 1) string {mustBeMember(options.Encoder, ["auto", "gpu", "cpu", "nvidia", "intel", "amd"])} = "auto"
                options.FFmpegPath (1, 1) string = ""
                options.CancelFcn (1, 1) function_handle = @() false
                options.ProgressFcn (1, 1) function_handle = @(~) []
            end
            app.assertInteractive();
            wasPlaying = app.State == "Playing";
            app.assertExportIdle();
            app.pausePlayback();
            previousTime = app.CurrentTime;
            app.State = "Exporting";
            app.ExportCancelRequested = false;
            cleanup = onCleanup(@() app.restoreAfterExport(previousTime, wasPlaying));
            app.enableControls(false);
            if options.ShowProgress
                app.ProgressDialog = uiprogressdlg(app.UIFigure, ...
                    Title = "导出 MP4", Message = "准备视频帧…", Cancelable = "on");
            end
            report = exportRaceReplayVideo(app.Data, filePath, ...
                FrameRate = options.FrameRate, Resolution = options.Resolution, ...
                TimeRange = options.TimeRange, Speed = options.Speed, ...
                View = string(app.ViewDropDown.Value), FollowSpan = app.SpanField.Value, ...
                ShowValues = app.ValuesCheckBox.Value, ShowStats = app.StatsCheckBox.Value, ...
                ShowGG = app.GGCheckBox.Value, ShowMap = app.MapCheckBox.Value, ...
                ShowPedal = app.PedalCheckBox.Value, ...
                Renderer = options.Renderer, ...
                Encoder = options.Encoder, FFmpegPath = options.FFmpegPath, ...
                Overwrite = options.Overwrite, ...
                CancelFcn = @() app.isExportCancelled(options.CancelFcn), ...
                ProgressFcn = @(progress) app.onExportProgress(progress, options.ProgressFcn));
            clear cleanup
        end

        function job = exportVideoAsync(app, filePath, options)
            arguments
                app
                filePath (1, 1) string
                options.FrameRate (1, 1) double {mustBePositive, mustBeFinite} = 30
                options.Resolution (1, 2) double {mustBePositive, mustBeInteger} = [1920, 1080]
                options.TimeRange (1, 2) double = [NaN, NaN]
                options.Speed (1, 1) double {mustBePositive, mustBeFinite} = 1
                options.Overwrite (1, 1) logical = false
                options.ShowProgress (1, 1) logical = true
                options.Renderer (1, 1) string {mustBeMember(options.Renderer, ["graphics", "ui"])} = "graphics"
                options.Encoder (1, 1) string {mustBeMember(options.Encoder, ["auto", "gpu", "cpu", "nvidia", "intel", "amd"])} = "auto"
                options.FFmpegPath (1, 1) string = ""
            end
            app.assertInteractive();
            app.assertExportIdle();
            if ~isempty(app.ExportJob) && isvalid(app.ExportJob), delete(app.ExportJob); end
            showProgress = options.ShowProgress;
            options = rmfield(options, "ShowProgress");
            options.View = string(app.ViewDropDown.Value);
            options.FollowSpan = app.SpanField.Value;
            options.ShowValues = app.ValuesCheckBox.Value;
            options.ShowStats = app.StatsCheckBox.Value;
            options.ShowGG = app.GGCheckBox.Value;
            options.ShowMap = app.MapCheckBox.Value;
            options.ShowPedal = app.PedalCheckBox.Value;
            job = RaceReplayExportJob(app.Data, filePath, options);
            app.ExportJob = job;
            app.AsyncStatus = "后台导出准备中";
            app.ExportButton.Text = "导出进度";
            if isempty(app.ExportPollTimer) || ~isvalid(app.ExportPollTimer)
                app.ExportPollTimer = timer(Name = "FSAERaceReplayExport", ...
                    ExecutionMode = "fixedSpacing", Period = 0.25, BusyMode = "drop", ...
                    TimerFcn = @(~, ~) app.pollExport());
            end
            if showProgress, app.openAsyncProgress(); end
            if string(app.ExportPollTimer.Running) == "off", start(app.ExportPollTimer); end
            app.updateStatus();
        end

        function cancelVideoExport(app)
            if ~isempty(app.ExportJob) && isvalid(app.ExportJob), app.ExportJob.cancel(); end
        end

        function value = get.Data(app), value = app.ViewModel.Data; end
        function value = get.LastFrame(app), value = app.ViewModel.LastFrame; end
        function value = get.CurrentTime(app), value = app.ViewModel.CurrentTime; end
        function value = get.State(app), value = app.ViewModel.State; end
        function value = get.PlaybackSpeed(app), value = app.ViewModel.PlaybackSpeed; end
        function set.State(app, value), app.ViewModel.setState(value); end
    end

    methods (Access = private)
        function onPlaybackState(app)
            if isempty(app.PlaybackTimer) || ~isvalid(app.PlaybackTimer), return; end
            if app.State == "Playing"
                app.PlayButton.Text = "暂停";
                if string(app.PlaybackTimer.Running) == "off", start(app.PlaybackTimer); end
            else
                stop(app.PlaybackTimer);
                app.PlayButton.Text = "播放";
            end
            if ~isempty(app.StatusLabel) && isgraphics(app.StatusLabel), app.updateStatus(); end
        end

        function assertExportIdle(app)
            assert(isempty(app.ExportJob) || ~isvalid(app.ExportJob) || app.ExportJob.isDone(), ...
                "FSAE:Replay:ExportBusy", "A background video export is already running.");
        end

        function openAsyncProgress(app)
            if ~isempty(app.AsyncProgressDialog) && isgraphics(app.AsyncProgressDialog)
                app.AsyncProgressDialog.Visible = "on";
                return
            end
            app.AsyncProgressDialog = uifigure(Name = "后台导出 MP4", ...
                Position = [300, 240, 450, 150], Resize = "off", ...
                CloseRequestFcn = @(src, ~) delete(src));
            grid = uigridlayout(app.AsyncProgressDialog, [2, 2], ...
                RowHeight = {'1x', 32}, ColumnWidth = {'1x', '1x'});
            app.AsyncProgressLabel = uilabel(grid, Text = "正在准备后台导出…", WordWrap = "on");
            app.AsyncProgressLabel.Layout.Column = [1, 2];
            uibutton(grid, Text = "隐藏进度", ButtonPushedFcn = @(~, ~) delete(app.AsyncProgressDialog));
            uibutton(grid, Text = "取消导出", ButtonPushedFcn = @(~, ~) app.cancelVideoExport());
        end

        function pollExport(app)
            if ~isvalid(app) || app.State == "Closing", return; end
            try
                app.ExportJob.poll();
            catch exception
                % Surface IPC/worker failures instead of silently stopping a timer.
                app.ExportJob.cancel("状态读取失败：" + string(exception.message));
                app.AsyncStatus = "后台导出状态读取失败：" + string(exception.message);
                app.updateStatus();
                return
            end
            job = app.ExportJob;
            if job.State == "Cancelling"
                app.AsyncStatus = "正在取消后台导出";
            elseif job.State == "Running"
                app.AsyncStatus = string(sprintf('后台导出 %.0f%% · 帧 %d / %d', ...
                    job.Progress.Fraction * 100, job.Progress.FrameCount, job.Progress.TotalFrames));
            end
            if job.isDone()
                stop(app.ExportPollTimer);
                app.ExportButton.Text = "导出 MP4";
                if job.State == "Finished"
                    encodingLabel = "MATLAB 编码";
                    if job.Report.UsingGPU, encodingLabel = "GPU 编码"; end
                    app.AsyncStatus = "视频已保存：" + job.Report.File + "（" + encodingLabel + "）";
                elseif job.State == "Cancelled"
                    app.AsyncStatus = "后台视频导出已取消";
                    if job.CancellationReason ~= ""
                        app.AsyncStatus = "后台视频导出已停止：" + job.CancellationReason;
                    end
                else
                    app.AsyncStatus = "后台视频导出失败";
                    uialert(app.UIFigure, job.Error.Message, "视频导出失败");
                end
                if ~isempty(app.AsyncProgressDialog) && isgraphics(app.AsyncProgressDialog)
                    delete(app.AsyncProgressDialog);
                end
            elseif ~isempty(app.AsyncProgressLabel) && isgraphics(app.AsyncProgressLabel)
                app.AsyncProgressLabel.Text = char(app.AsyncStatus);
            end
            app.updateStatus();
        end

        function createComponents(app)
            if app.OwnsFigure
                app.UIFigure = uifigure(Name = "FSAE 赛事回放", Visible = "off", ...
                    Position = [80, 60, app.WindowSize], ...
                    CloseRequestFcn = @(~, ~) app.requestClose());
                app.Parent = app.UIFigure;
            else
                app.UIFigure = ancestor(app.Parent, "figure");
            end
            app.RootGrid = uigridlayout(app.Parent, [4, 1], ...
                RowHeight = {42, '1x', 38, 38}, Padding = [8, 8, 8, 8], RowSpacing = 5);
            app.ControlGrid = uigridlayout(app.RootGrid, [1, 18], ...
                ColumnWidth = {65, 55, 62, 62, 38, 70, 115, 64, 67, 65, 72, ...
                    72, 72, 72, 83, 100, 100, '1x'}, ...
                Padding = [0, 0, 0, 0], ColumnSpacing = 5);
            app.ControlGrid.Layout.Row = 1;
            app.PlayButton = uibutton(app.ControlGrid, Text = "播放", ...
                ButtonPushedFcn = @(~, ~) app.togglePlayback());
            uibutton(app.ControlGrid, Text = "归零", ...
                ButtonPushedFcn = @(~, ~) app.seek(app.Data.Time(1)));
            uibutton(app.ControlGrid, Text = "上一帧", ...
                ButtonPushedFcn = @(~, ~) app.step(-1));
            uibutton(app.ControlGrid, Text = "下一帧", ...
                ButtonPushedFcn = @(~, ~) app.step(1));
            uilabel(app.ControlGrid, Text = "倍速");
            app.SpeedDropDown = uidropdown(app.ControlGrid, ...
                Items = {'0.25×', '0.5×', '1×', '2×', '4×'}, ...
                ItemsData = [0.25, 0.5, 1, 2, 4], Value = 1, ...
                ValueChangedFcn = @(src, ~) app.setPlaybackSpeed(src.Value));
            app.ViewDropDown = uidropdown(app.ControlGrid, ...
                Items = {'跟车 · 北向', '跟车 · 车头朝上', '全景'}, ...
                ItemsData = {'north', 'heading', 'overview'}, Value = 'north', ...
                ValueChangedFcn = @(src, ~) app.setView(string(src.Value)));
            uilabel(app.ControlGrid, Text = "视野 (m)");
            app.SpanField = uieditfield(app.ControlGrid, "numeric", ...
                Limits = [6, 200], Value = 18, ...
                ValueChangedFcn = @(~, ~) app.updateFrame(app.CurrentTime));
            app.ValuesCheckBox = uicheckbox(app.ControlGrid, Text = "轮旁值", Value = true, ...
                ValueChangedFcn = @(~, ~) app.updateFrame(app.CurrentTime));
            app.StatsCheckBox = uicheckbox(app.ControlGrid, Text = "数据表", Value = true, ...
                ValueChangedFcn = @(~, ~) app.updateFrame(app.CurrentTime));
            app.GGCheckBox = uicheckbox(app.ControlGrid, Text = "实时GG", Value = true, ...
                ValueChangedFcn = @(~, ~) app.updateFrame(app.CurrentTime));
            app.MapCheckBox = uicheckbox(app.ControlGrid, Text = "赛道图", Value = true, ...
                ValueChangedFcn = @(~, ~) app.updateFrame(app.CurrentTime));
            app.PedalCheckBox = uicheckbox(app.ControlGrid, Text = "踏板图", Value = true, ...
                ValueChangedFcn = @(~, ~) app.updateFrame(app.CurrentTime));
            uibutton(app.ControlGrid, Text = "加载赛道", ...
                ButtonPushedFcn = @(~, ~) app.browseTrack());
            uibutton(app.ControlGrid, Text = "加载参数快照", ...
                ButtonPushedFcn = @(~, ~) app.browseSnapshot());
            app.ExportButton = uibutton(app.ControlGrid, Text = "导出 MP4", ...
                ButtonPushedFcn = @(~, ~) app.onExportButton());
            app.ContentHost = uigridlayout(app.RootGrid, [1, 1], Padding = [0, 0, 0, 0]);
            app.ContentHost.Layout.Row = 2;
            app.View = createRaceReplayView(app.ContentHost, app.Data);
            app.TimelineGrid = uigridlayout(app.RootGrid, [1, 2], ...
                ColumnWidth = {'1x', 180}, Padding = [8, 2, 8, 0]);
            app.TimelineGrid.Layout.Row = 3;
            upper = max(app.Data.Time(end), app.Data.Time(1) + 1e-6);
            app.TimeSlider = uislider(app.TimelineGrid, ...
                Limits = [app.Data.Time(1), upper], Value = app.Data.Time(1), ...
                MajorTicks = [], MinorTicks = [], ...
                ValueChangedFcn = @(~, event) app.seek(event.Value));
            app.TimeLabel = uilabel(app.TimelineGrid, HorizontalAlignment = "right");
            app.StatusLabel = uilabel(app.RootGrid, FontSize = 10, WordWrap = "on");
            app.StatusLabel.Layout.Row = 4;
            setappdata(app.Parent, "FSAERaceReplayApp", app);
        end

        function updateFrame(app, time)
            if app.Rendering || app.State == "Closing", return; end
            app.ViewModel.sample(time);
        end

        function renderCurrentFrame(app)
            if app.Rendering || app.State == "Closing", return; end
            app.Rendering = true;
            cleanup = onCleanup(@() app.finishRendering());
            renderRaceReplayFrame(app.View, app.Data, app.LastFrame, ...
                View = string(app.ViewDropDown.Value), FollowSpan = app.SpanField.Value, ...
                ShowValues = app.ValuesCheckBox.Value, ShowStats = app.StatsCheckBox.Value, ...
                ShowGG = app.GGCheckBox.Value, ShowMap = app.MapCheckBox.Value, ...
                ShowPedal = app.PedalCheckBox.Value);
            app.TimeSlider.Value = app.CurrentTime;
            app.TimeLabel.Text = sprintf('%.2f / %.2f s', app.CurrentTime, app.Data.Time(end));
            app.updateStatus();
            clear cleanup
        end

        function finishRendering(app)
            if isvalid(app), app.Rendering = false; end
        end

        function updateStatus(app)
            if ~isvalid(app) || isempty(app.StatusLabel) || ~isgraphics(app.StatusLabel)
                return
            end
            label = "已暂停";
            if app.State == "Playing", label = "播放中"; end
            if app.State == "Exporting", label = "导出中"; end
            app.StatusLabel.Text = char(label + " | " + app.Data.TrackSource + ...
                " | " + app.Data.Geometry.Source + " | " + app.LastFrame.Pedals.Source);
            if app.AsyncStatus ~= ""
                app.StatusLabel.Text = char(string(app.StatusLabel.Text) + " | " + app.AsyncStatus);
            end
        end

        function onTick(app)
            if ~isvalid(app) || app.State ~= "Playing" || app.Rendering, return; end
            app.ViewModel.tick();
            drawnow limitrate
        end

        function togglePlayback(app)
            if app.State == "Playing", app.pausePlayback(); else, app.play(); end
        end

        function assertInteractive(app)
            app.ViewModel.assertInteractive();
        end

        function replaceData(app)
            delete(app.View.Grid);
            app.View = createRaceReplayView(app.ContentHost, app.Data);
            app.TimeSlider.Limits = [app.Data.Time(1), ...
                max(app.Data.Time(end), app.Data.Time(1) + 1e-6)];
            app.initializeSceneLayout();
        end

        function initializeSceneLayout(app)
            % Flush the complete controller and its ancestor grids once;
            % hidden containers do not invoke SizeChangedFcn themselves.
            drawnow;
            pause(0.05);
            drawnow;
            if ~isvalid(app) || isempty(app.View) || ...
                    ~isfield(app.View, "ScenePanel") || ~isgraphics(app.View.ScenePanel)
                return
            end
            panel = app.View.ScenePanel;
            panel.SizeChangedFcn(panel, []);
        end

        function browseTrack(app)
            app.pausePlayback();
            [file, folder] = uigetfile('*.mat', '选择与此结果对应的赛道');
            if isequal(file, 0), return; end
            try
                path = string(fullfile(folder, file));
                app.ViewModel.loadTrack(path);
            catch exception
                uialert(app.UIFigure, exception.message, "赛道加载失败");
            end
        end

        function browseSnapshot(app)
            app.pausePlayback();
            [file, folder] = uigetfile('*.mat', '选择历史运行参数快照或带快照的结果');
            if isequal(file, 0), return; end
            try
                app.ViewModel.loadSnapshot(string(fullfile(folder, file)));
            catch exception
                uialert(app.UIFigure, exception.message, "快照加载失败");
            end
        end

        function enableControls(app, enabled)
            value = "off";
            if enabled, value = "on"; end
            for type = ["uibutton", "uidropdown", "uieditfield", "uicheckbox", "uislider"]
                controls = findall(app.RootGrid, Type = type);
                for control = reshape(controls, 1, [])
                    control.Enable = value;
                end
            end
        end

        function cancelled = isExportCancelled(app, external)
            cancelled = ~isvalid(app);
            if cancelled, return; end
            cancelled = app.ExportCancelRequested || external();
            if ~isempty(app.ProgressDialog) && isvalid(app.ProgressDialog)
                cancelled = cancelled || app.ProgressDialog.CancelRequested;
            end
        end

        function onExportProgress(app, progress, external)
            if ~isvalid(app), return; end
            if ~isempty(app.ProgressDialog) && isvalid(app.ProgressDialog)
                app.ProgressDialog.Value = progress.Fraction;
                app.ProgressDialog.Message = sprintf('帧 %d / %d · t = %.2f s', ...
                    progress.FrameCount, progress.TotalFrames, progress.Time);
            end
            external(progress);
        end

        function restoreAfterExport(app, time, wasPlaying)
            if ~isvalid(app), return; end
            if ~isempty(app.ProgressDialog) && isvalid(app.ProgressDialog)
                delete(app.ProgressDialog);
            end
            app.ProgressDialog = [];
            if app.PendingClose
                delete(app);
                return
            end
            app.State = "Paused";
            app.enableControls(true);
            app.updateFrame(time);
            if wasPlaying, app.play(); end
        end

        function requestClose(app)
            if app.State == "Exporting"
                app.ExportCancelRequested = true;
                app.PendingClose = true;
            else
                delete(app);
            end
        end

        function openExportDialog(app)
            app.assertExportIdle();
            app.ExportDialog = uifigure(Name = "MP4 导出设置", ...
                Position = [250, 180, 470, 390], WindowStyle = "modal");
            gridHandle = uigridlayout(app.ExportDialog, [7, 2], ...
                RowHeight = {36, 36, 36, 36, 36, '1x', 36}, ColumnWidth = {150, '1x'});
            uilabel(gridHandle, Text = "起始仿真时间 (s)");
            timeLimits = [app.Data.Time(1), max(app.Data.Time(end), app.Data.Time(1) + 1e-6)];
            startField = uieditfield(gridHandle, "numeric", ...
                Value = app.Data.Time(1), Limits = timeLimits);
            uilabel(gridHandle, Text = "结束仿真时间 (s)");
            endField = uieditfield(gridHandle, "numeric", ...
                Value = app.Data.Time(end), Limits = timeLimits);
            uilabel(gridHandle, Text = "帧率 (fps)");
            rateField = uieditfield(gridHandle, "numeric", Value = 30, ...
                Limits = [1, 60], RoundFractionalValues = "on");
            uilabel(gridHandle, Text = "输出分辨率");
            resolution = uidropdown(gridHandle, ...
                Items = {'1920×1080', '1280×720'}, Value = '1920×1080');
            uilabel(gridHandle, Text = "视频编码");
            encoderField = uidropdown(gridHandle, ...
                Items = {'自动（识别显卡）', 'GPU 硬件编码', 'NVIDIA 显卡', 'Intel 显卡（Arc）', 'AMD 显卡', 'CPU 编码'}, ...
                ItemsData = {'auto', 'gpu', 'nvidia', 'intel', 'amd', 'cpu'}, Value = 'auto');
            hint = uilabel(gridHandle, Text = sprintf( ...
                '使用当前视角及 %.2g× 倍速。后台导出，可继续回放；进度窗口可取消。', app.PlaybackSpeed), ...
                WordWrap = "on");
            hint.Layout.Column = [1, 2];
            uibutton(gridHandle, Text = "取消", ...
                ButtonPushedFcn = @(~, ~) delete(app.ExportDialog));
            uibutton(gridHandle, Text = "选择文件并导出", ...
                ButtonPushedFcn = @(~, ~) exportSelected());

            function exportSelected()
                range = [startField.Value, endField.Value];
                rate = rateField.Value;
                encoderMode = string(encoderField.Value);
                outputResolution = [1920, 1080];
                if strcmp(resolution.Value, '1280×720'), outputResolution = [1280, 720]; end
                if range(2) < range(1)
                    uialert(app.ExportDialog, "结束时间不能早于起始时间。", "时间范围无效");
                    return
                end
                [file, folder] = uiputfile('*.mp4', '保存赛事回放视频', 'race_replay.mp4');
                if isequal(file, 0), return; end
                delete(app.ExportDialog);
                try
                    app.exportVideoAsync(fullfile(folder, file), FrameRate = rate, ...
                        Resolution = outputResolution, TimeRange = range, Speed = app.PlaybackSpeed, ...
                        Encoder = encoderMode, Overwrite = true);
                catch exception
                    if isvalid(app), uialert(app.UIFigure, exception.message, "视频导出失败"); end
                end
            end
        end

        function onExportButton(app)
            if ~isempty(app.ExportJob) && isvalid(app.ExportJob) && ~app.ExportJob.isDone()
                app.openAsyncProgress();
            else
                app.openExportDialog();
            end
        end
    end
end

function invokeIfValid(app, action)
if ~isempty(app) && isvalid(app)
    action(app);
end
end
