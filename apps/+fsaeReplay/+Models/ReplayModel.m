classdef ReplayModel < handle
    %REPLAYMODEL Historical result and its explicit geometry overrides.
    properties (SetObservable, SetAccess = private)
        Data (1, 1) struct
    end
    properties (Access = private)
        Source
        Snapshot = struct
        Track = struct
        TrackFile (1, 1) string = ""
        ProjectRoot (1, 1) string = ""
    end
    methods
        function model = ReplayModel(source, options)
            arguments
                source
                options.TrackFile (1, 1) string = ""
                options.Track (1, 1) struct = struct
                options.Snapshot (1, 1) struct = struct
                options.ProjectRoot (1, 1) string = ""
            end
            model.Source = source;
            model.TrackFile = options.TrackFile;
            model.Track = options.Track;
            model.Snapshot = options.Snapshot;
            model.ProjectRoot = options.ProjectRoot;
            model.Data = prepareRaceReplayData(source, TrackFile = model.TrackFile, ...
                Track = model.Track, Snapshot = model.Snapshot, ProjectRoot = model.ProjectRoot);
        end
        function loadResult(model, source)
            prepared = prepareRaceReplayData(source, ProjectRoot = model.ProjectRoot);
            model.Source = source;
            model.TrackFile = "";
            model.Track = struct;
            model.Snapshot = struct;
            model.Data = prepared;
        end
        function loadTrack(model, path)
            prepared = prepareRaceReplayData(model.Source, TrackFile = path, ...
                Snapshot = model.Snapshot, ProjectRoot = model.ProjectRoot);
            model.TrackFile = path;
            model.Track = struct;
            model.Data = prepared;
        end
        function loadSnapshot(model, path)
            loaded = load(path);
            snapshot = raceReplayValue(loaded, "snapshot", ...
                raceReplayValue(loaded, "result.Meta.Replay", struct));
            assert(~isempty(fieldnames(snapshot)), "FSAE:Replay:Snapshot", ...
                "MAT 文件需包含 snapshot 或 result.Meta.Replay。");
            prepared = prepareRaceReplayData(model.Source, TrackFile = model.TrackFile, ...
                Track = model.Track, Snapshot = snapshot, ProjectRoot = model.ProjectRoot);
            model.Snapshot = snapshot;
            model.Data = prepared;
        end
        function frame = sample(model, time)
            frame = sampleRaceReplayFrame(model.Data, time);
        end
    end
end
