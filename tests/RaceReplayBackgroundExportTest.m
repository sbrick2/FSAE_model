classdef RaceReplayBackgroundExportTest < matlab.unittest.TestCase
    %RACEREPLAYBACKGROUNDEXPORTTEST Actual process, MP4 and cancellation checks.
    properties (Access = private)
        App
        Folder
    end
    properties (TestParameter)
        HardwareVendor = struct("nvidia", "nvidia", "intel", "intel", "amd", "amd")
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "apps")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "replay")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "reporting")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tests", "helpers")));
            testCase.assumeTrue(ispc, "Independent MATLAB video processes require Windows.");
        end
    end
    methods (TestMethodSetup)
        function launchApp(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Folder = string(fixture.Folder);
            testCase.App = FSAERaceReplayApp(createRaceReplayTestResult(), Visible = "off");
            testCase.addTeardown(@() deleteIfValid(testCase.App));
        end
    end
    methods (Test)
        function backgroundExportKeepsPlaybackInteractiveAndCapturesOriginalData(testCase)
            job = testCase.App.exportVideoAsync(fullfile(testCase.Folder, "后台 ' 空格.mp4"), ...
                TimeRange = [0, 0.5], FrameRate = 4, Resolution = [640, 360], ...
                Encoder = "cpu", ShowProgress = false);
            testCase.verifyFalse(job.isDone());
            testCase.verifyError(@() testCase.App.exportVideoAsync(fullfile(testCase.Folder, "second.mp4")), ...
                "FSAE:Replay:ExportBusy");
            testCase.App.seek(1.5);
            testCase.verifyEqual(testCase.App.CurrentTime, 1.5, AbsTol = 1e-10);
            testCase.verifyEqual(string(testCase.App.PlayButton.Enable), "on");
            testCase.verifyEqual(string(testCase.App.TimeSlider.Enable), "on");
            % Leave enough playback time for a cold UI renderer under load.
            testCase.App.seek(0);
            testCase.App.setPlaybackSpeed(0.25);
            testCase.App.play();
            testCase.verifyEqual(testCase.App.State, "Playing");
            testCase.App.pausePlayback();
            result = createRaceReplayTestResult();
            result.Time = result.Time + 10;
            testCase.App.loadResult(result);
            report = job.wait(120);
            video = VideoReader(report.File);
            testCase.verifyFalse(report.Cancelled);
            testCase.verifyEqual(report.FrameCount, 2);
            testCase.verifyEqual(report.TimeRange, [0, 0.5], AbsTol = 1e-10);
            testCase.verifyEqual([video.Width, video.Height, video.FrameRate], [640, 360, 4]);
            testCase.verifyEqual(video.Duration, 0.5, AbsTol = 1e-6);
            testCase.verifyEqual(testCase.App.CurrentTime, 10, AbsTol = 1e-10);
            % A script can queue another task as soon as wait() returns,
            % before the UI's completion timer has had its next tick.
            secondFile = fullfile(testCase.Folder, "second.mp4");
            second = testCase.App.exportVideoAsync(secondFile, TimeRange = [10, 10.5], ...
                FrameRate = 4, Resolution = [640, 360], Encoder = "cpu", ShowProgress = false);
            second.cancel();
            cancelled = second.wait(120);
            testCase.verifyTrue(cancelled.Cancelled);
            testCase.verifyFalse(isfile(secondFile));
        end

        function cancelAfterFirstFramePreservesDestination(testCase)
            file = fullfile(testCase.Folder, "existing.mp4");
            writeSentinel(file);
            job = testCase.App.exportVideoAsync(file, TimeRange = [0, 3], FrameRate = 30, ...
                Resolution = [1280, 720], Encoder = "cpu", ShowProgress = false, Overwrite = true);
            waitForProgress(job);
            testCase.App.cancelVideoExport();
            report = job.wait(120);
            testCase.verifyTrue(report.Cancelled);
            testCase.verifyGreaterThan(report.FrameCount, 0);
            testCase.verifyEqual(fileread(file), 'original video');
            testCase.verifyEqual(numel(dir(fullfile(testCase.Folder, "*.mp4"))), 1);
        end

        function progressReadConflictKeepsExportRunningAndRecovers(testCase)
            file = fullfile(testCase.Folder, "read-conflict.mp4");
            job = testCase.App.exportVideoAsync(file, TimeRange = [0, 3], FrameRate = 30, ...
                Resolution = [640, 360], Encoder = "cpu", ShowProgress = false);
            waitForProgress(job);
            stream = lockProgress(fullfile(job.Folder, "progress.mat"));
            testCase.addTeardown(@() stream.Dispose());
            previousProgress = job.Progress;

            job.poll();

            testCase.verifyEqual(job.State, "Running");
            testCase.verifyEqual(job.Progress, previousProgress);
            testCase.verifyNotEmpty(job.ProgressReadError);
            testCase.verifyFalse(isfile(fullfile(job.Folder, "cancel")));
            stream.Dispose();
            job.poll();
            testCase.verifyEmpty(job.ProgressReadError);
            report = job.wait(120);
            testCase.verifyFalse(report.Cancelled);
            testCase.verifyEqual(report.FrameCount, 90);
            video = VideoReader(file);
            testCase.verifyEqual(video.NumFrames, 90);
            testCase.verifyEqual(video.Duration, 3, AbsTol = 1e-3);
        end

        function cancellationRetainsItsDiagnosticReason(testCase)
            file = fullfile(testCase.Folder, "diagnostic-cancel.mp4");
            job = testCase.App.exportVideoAsync(file, TimeRange = [0, 3], FrameRate = 30, ...
                Resolution = [640, 360], Encoder = "cpu", ShowProgress = false);
            waitForProgress(job);
            reason = "状态读取失败：诊断原因";

            job.cancel(reason);
            report = job.wait(120);

            testCase.verifyTrue(report.Cancelled);
            testCase.verifyEqual(job.CancellationReason, reason);
            testCase.verifyFalse(isfile(file));
            pause(0.3);
            testCase.verifyTrue(contains(string(testCase.App.StatusLabel.Text), reason));
        end

        function closingEmbeddedParentCleansWorkerAndTimers(testCase)
            parent = uifigure(Visible = "off");
            testCase.addTeardown(@() deleteIfValid(parent));
            host = uigridlayout(parent, [1, 1]);
            replay = FSAERaceReplayApp(createRaceReplayTestResult(), Parent = host);
            testCase.addTeardown(@() deleteIfValid(replay));
            file = fullfile(testCase.Folder, "parent-close.mp4");
            job = replay.exportVideoAsync(file, TimeRange = [0, 3], FrameRate = 30, ...
                Resolution = [1280, 720], Encoder = "cpu", ShowProgress = false);
            waitForProgress(job);
            folder = job.Folder;
            replayTimer = replay.PlaybackTimer;
            close(parent);
            waitForFolderRemoval(folder);
            testCase.verifyFalse(isvalid(replayTimer));
            testCase.verifyFalse(isvalid(replay));
            testCase.verifyFalse(isfolder(folder));
            testCase.verifyFalse(isfile(file));
            testCase.verifyEmpty(dir(fullfile(testCase.Folder, "*.mp4")));
        end

        function workerEncoderFailurePreservesDestination(testCase)
            file = fullfile(testCase.Folder, "failure.mp4");
            writeSentinel(file);
            job = testCase.App.exportVideoAsync(file, TimeRange = [0, 0.5], FrameRate = 4, ...
                Resolution = [640, 360], Encoder = "gpu", FFmpegPath = fullfile(testCase.Folder, "missing.exe"), ...
                ShowProgress = false, Overwrite = true);
            testCase.verifyError(@() job.wait(120), "FSAE:Replay:FFmpegMissing");
            testCase.verifyEqual(job.State, "Failed");
            testCase.verifyEqual(fileread(file), 'original video');
            testCase.verifyEqual(numel(dir(fullfile(testCase.Folder, "*.mp4"))), 1);
        end

        function automaticEncoderFallsBackWhenFFmpegIsMissing(testCase)
            encoder = resolveRaceReplayEncoder("auto", fullfile(testCase.Folder, "missing.exe"));
            testCase.verifyFalse(encoder.UsingGPU);
            testCase.verifyEqual(encoder.Name, "VideoWriter");
            testCase.verifyNotEmpty(encoder.FallbackReason);
        end

        function gpuStreamPreservesRGBOrderAndFrameMetadata(testCase, HardwareVendor)
            encoder = availableHardwareEncoder(HardwareVendor);
            testCase.assumeTrue(encoder.UsingGPU, encoder.FallbackReason);
            file = fullfile(testCase.Folder, "rgb.mp4");
            writer = RaceReplayFFmpegWriter(file, encoder, 4, [256, 256]);
            testCase.addTeardown(@() deleteIfValid(writer));
            rgb = zeros(256, 256, 3, "uint8");
            rgb(:, 1:128, 1) = 255;
            rgb(:, 129:256, 2) = 255;
            writeVideo(writer, rgb);
            close(writer);
            video = VideoReader(file);
            decoded = readFrame(video);
            testCase.verifyEqual([video.Width, video.Height, video.FrameRate], [256, 256, 4]);
            testCase.verifyEqual(video.Duration, 0.25, AbsTol = 1e-6);
            testCase.verifyEqual(double(reshape(decoded(100, 64, :), 1, 3)), [255, 0, 0], AbsTol = 10);
            testCase.verifyEqual(double(reshape(decoded(100, 192, :), 1, 3)), [0, 255, 0], AbsTol = 10);
        end

        function backgroundAutomaticGpuExportPublishesVideo(testCase)
            encoder = resolveRaceReplayEncoder("auto");
            testCase.assumeTrue(encoder.UsingGPU, encoder.FallbackReason);

            job = testCase.App.exportVideoAsync(fullfile(testCase.Folder, "background-gpu.mp4"), ...
                TimeRange = [0, 0.5], FrameRate = 4, Resolution = [640, 360], ...
                Encoder = "auto", ShowProgress = false);
            report = job.wait(120);

            testCase.verifyTrue(report.UsingGPU);
            testCase.verifyEqual(report.Encoder, encoder.Name);
            testCase.verifyFalse(report.Cancelled);
            video = VideoReader(report.File);
            testCase.verifyEqual([video.Width, video.Height, video.FrameRate], [640, 360, 4]);
            testCase.verifyEqual(video.Duration, 0.5, AbsTol = 1e-6);
        end
    end
end

function encoder = availableHardwareEncoder(vendor)
try
    encoder = resolveRaceReplayEncoder(vendor);
catch exception
    encoder = struct("UsingGPU", false, "FallbackReason", string(exception.message));
end
end

function deleteIfValid(object)
if isvalid(object), delete(object); end
end

function writeSentinel(file)
handle = fopen(file, 'w');
cleanup = onCleanup(@() fclose(handle));
fwrite(handle, 'original video');
end

function waitForProgress(job)
clock = tic;
while job.Progress.FrameCount == 0 && ~job.isDone() && toc(clock) < 120
    job.poll();
    pause(0.05);
end
assert(job.Progress.FrameCount > 0 && ~job.isDone(), ...
    "FSAE:Replay:TestProgress", "Worker did not reach an in-flight video frame.");
end

function waitForFolderRemoval(folder)
clock = tic;
while isfolder(folder) && toc(clock) < 120
    pause(0.05);
end
end

function stream = lockProgress(file)
% A writer may be finishing a rename when the test first requests the lock.
for attempt = 1:20
    try
        stream = System.IO.File.Open(char(file), System.IO.FileMode.Open, ...
            System.IO.FileAccess.Read, System.IO.FileShare.None);
        return
    catch exception
        if attempt == 20, rethrow(exception); end
        pause(0.01);
    end
end
end
