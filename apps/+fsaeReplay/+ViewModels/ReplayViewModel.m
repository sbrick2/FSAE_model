classdef ReplayViewModel < handle
    %REPLAYVIEWMODEL Observable playback state, independent of UI components.
    properties (SetObservable, SetAccess = private)
        Data (1, 1) struct
        LastFrame (1, 1) struct
        CurrentTime (1, 1) double = 0
        State (1, 1) string = "Paused"
        PlaybackSpeed (1, 1) double = 1
    end
    properties (Access = private)
        Model
        ModelListener
        AnchorTime (1, 1) double = 0
        PlaybackClock
    end
    methods
        function vm = ReplayViewModel(model)
            arguments
                model (1, 1) fsaeReplay.Models.ReplayModel
            end
            vm.Model = model;
            vm.Data = model.Data;
            vm.sample(model.Data.Time(1));
            vm.ModelListener = addlistener(model, "Data", "PostSet", @(~, ~) vm.onDataChanged());
        end
        function delete(vm)
            if ~isempty(vm.ModelListener), delete(vm.ModelListener); end
            if ~isempty(vm.Model) && isvalid(vm.Model), delete(vm.Model); end
        end
        function loadResult(vm, source)
            vm.assertInteractive();
            vm.pause();
            vm.Model.loadResult(source);
        end
        function loadTrack(vm, path)
            vm.assertInteractive();
            vm.pause();
            vm.Model.loadTrack(path);
        end
        function loadSnapshot(vm, path)
            vm.assertInteractive();
            vm.pause();
            vm.Model.loadSnapshot(path);
        end
        function sample(vm, time)
            frame = vm.Model.sample(time);
            vm.CurrentTime = frame.Time;
            vm.LastFrame = frame;
        end
        function seek(vm, time)
            vm.assertInteractive();
            vm.pause();
            vm.State = "Seeking";
            vm.sample(time);
            vm.State = "Paused";
        end
        function step(vm, direction)
            vm.assertInteractive();
            if direction > 0
                index = find(vm.Data.Time > vm.CurrentTime + 1e-10, 1);
                if isempty(index), index = numel(vm.Data.Time); end
            else
                index = find(vm.Data.Time < vm.CurrentTime - 1e-10, 1, "last");
                if isempty(index), index = 1; end
            end
            vm.seek(vm.Data.Time(index));
        end
        function play(vm)
            vm.assertInteractive();
            if numel(vm.Data.Time) < 2 || vm.State == "Playing", return; end
            if vm.CurrentTime >= vm.Data.Time(end), vm.sample(vm.Data.Time(1)); end
            vm.AnchorTime = vm.CurrentTime;
            vm.PlaybackClock = tic;
            vm.State = "Playing";
        end
        function pause(vm)
            if vm.State == "Playing"
                time = vm.AnchorTime + toc(vm.PlaybackClock) * vm.PlaybackSpeed;
                vm.State = "Paused";
                vm.sample(time);
            end
        end
        function tick(vm)
            if vm.State ~= "Playing", return; end
            time = vm.AnchorTime + toc(vm.PlaybackClock) * vm.PlaybackSpeed;
            vm.sample(time);
            if time >= vm.Data.Time(end), vm.State = "Paused"; end
        end
        function setPlaybackSpeed(vm, speed)
            vm.assertInteractive();
            wasPlaying = vm.State == "Playing";
            vm.pause();
            vm.PlaybackSpeed = speed;
            if wasPlaying && vm.CurrentTime < vm.Data.Time(end), vm.play(); end
        end
        function setState(vm, value)
            vm.State = value;
        end
        function assertInteractive(vm)
            assert(~any(vm.State == ["Exporting", "Closing"]), ...
                "FSAE:Replay:Busy", "Replay is exporting synchronously or closing.");
        end
    end
    methods (Access = private)
        function onDataChanged(vm)
            vm.State = "Paused";
            vm.Data = vm.Model.Data;
            vm.sample(vm.Data.Time(1));
        end
    end
end
