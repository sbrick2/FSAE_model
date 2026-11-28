classdef RaceReplayJobMessageTest < matlab.unittest.TestCase
    %RACEREPLAYJOBMESSAGETEST Message publication under Windows sharing locks.
    properties (Access = private)
        Folder
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "replay")));
            testCase.assumeTrue(ispc, "Windows atomic replacement and sharing locks.");
        end
    end
    methods (TestMethodSetup)
        function createFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Folder = string(fixture.Folder);
        end
    end
    methods (Test)
        function replacementPublishesLatestCompleteMessage(testCase)
            first = struct("FrameCount", 1, "TotalFrames", 100);
            latest = struct("FrameCount", 2, "TotalFrames", 100);
            writeRaceReplayJobMessage(testCase.Folder, "progress", first);

            writeRaceReplayJobMessage(testCase.Folder, "progress", latest);

            message = load(fullfile(testCase.Folder, "progress.mat"), "payload");
            testCase.verifyEqual(message.payload, latest);
            testCase.verifyEqual(numel(dir(fullfile(testCase.Folder, "*.mat"))), 1);
        end

        function temporaryReadLockRetriesPublication(testCase)
            writeRaceReplayJobMessage(testCase.Folder, "progress", struct("FrameCount", 1));
            stream = lockMessage(fullfile(testCase.Folder, "progress.mat"));
            testCase.addTeardown(@() stream.Dispose());
            unlock = timer(StartDelay = 0.05, TimerFcn = @(~, ~) stream.Dispose());
            testCase.addTeardown(@() deleteTimer(unlock));
            latest = struct("FrameCount", 2);
            start(unlock);

            writeRaceReplayJobMessage(testCase.Folder, "progress", latest);

            message = load(fullfile(testCase.Folder, "progress.mat"), "payload");
            testCase.verifyEqual(message.payload, latest);
            testCase.verifyEqual(numel(dir(fullfile(testCase.Folder, "*.mat"))), 1);
        end

        function persistentReadLockPreservesPreviousMessage(testCase)
            original = struct("FrameCount", 1);
            writeRaceReplayJobMessage(testCase.Folder, "progress", original);
            stream = lockMessage(fullfile(testCase.Folder, "progress.mat"));
            testCase.addTeardown(@() stream.Dispose());

            testCase.verifyError(@() writeRaceReplayJobMessage(testCase.Folder, ...
                "progress", struct("FrameCount", 2)), "FSAE:Replay:JobMessage");

            stream.Dispose();
            message = load(fullfile(testCase.Folder, "progress.mat"), "payload");
            testCase.verifyEqual(message.payload, original);
            testCase.verifyEqual(numel(dir(fullfile(testCase.Folder, "*.mat"))), 1);
        end
    end
end

function stream = lockMessage(file)
stream = System.IO.File.Open(char(file), System.IO.FileMode.Open, ...
    System.IO.FileAccess.Read, System.IO.FileShare.None);
end

function deleteTimer(value)
if isvalid(value)
    stop(value);
    delete(value);
end
end
