classdef FSAERaceReplayApp < fsaeReplay.Views.ReplayView
    %FSAERACEREPLAYAPP Public entry point for the race replay MVVM application.
    methods
        function app = FSAERaceReplayApp(source, options)
            arguments
                source
                options.Visible (1, 1) string {mustBeMember(options.Visible, ["on", "off"])} = "on"
                options.TrackFile (1, 1) string = ""
                options.Track (1, 1) struct = struct
                options.Snapshot (1, 1) struct = struct
                options.FrameRate (1, 1) double {mustBePositive, mustBeFinite} = 20
                options.WindowSize (1, 2) double {mustBePositive, mustBeFinite} = [1400, 850]
                options.Parent = []
                options.ProjectRoot (1, 1) string = ""
            end
            model = fsaeReplay.Models.ReplayModel(source, TrackFile = options.TrackFile, ...
                Track = options.Track, Snapshot = options.Snapshot, ProjectRoot = options.ProjectRoot);
            vm = fsaeReplay.ViewModels.ReplayViewModel(model);
            args = namedargs2cell(options);
            app@fsaeReplay.Views.ReplayView(vm, args{:});
        end
    end
end
