classdef RaceReplayEncoderSelectionTest < matlab.mock.TestCase
    %RACEREPLAYENCODERSELECTIONTEST Exercise device failures without GPU drivers.
    properties (Access = private)
        Executable
        Processes = {}
        Behaviors = {}
        SeenEncoders = strings(1, 0)
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "replay")));
            testCase.assumeTrue(ispc, "Hardware encoding currently requires Windows.");
        end
    end
    methods (TestMethodSetup)
        function createExecutablePlaceholder(testCase)
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Executable = string(fullfile(folder.Folder, "probe.exe"));
            fclose(fopen(testCase.Executable, 'w'));
        end
    end
    methods (Test)
        function automaticModeSelectsIntelWhenNvidiaFails(testCase)
            testCase.prepareProcesses([1, 0]);

            encoder = testCase.resolve("auto");

            testCase.verifyEqual(encoder.Name, "h264_qsv");
            testCase.verifyTrue(encoder.UsingGPU);
            testCase.verifyEqual(testCase.SeenEncoders, ["h264_nvenc", "h264_qsv"]);
            testCase.verifyProbesDisposed();
        end

        function automaticModeSelectsAmdWhenOtherVendorsFail(testCase)
            testCase.prepareProcesses([1, 1, 0]);

            encoder = testCase.resolve("auto");

            testCase.verifyEqual(encoder.Name, "h264_amf");
            testCase.verifyTrue(encoder.UsingGPU);
            testCase.verifyEqual(testCase.SeenEncoders, ["h264_nvenc", "h264_qsv", "h264_amf"]);
            testCase.verifyProbesDisposed();
        end

        function automaticModeFallsBackWithAllFailureReasons(testCase)
            testCase.prepareProcesses([1, 1, 1]);

            encoder = testCase.resolve("auto");

            testCase.verifyFalse(encoder.UsingGPU);
            testCase.verifyEqual(encoder.Name, "VideoWriter");
            testCase.verifyTrue(all(contains(encoder.FallbackReason, ...
                ["h264_nvenc", "h264_qsv", "h264_amf"])));
            testCase.verifyProbesDisposed();
        end

        function forcedIntelDoesNotTryAnotherVendor(testCase)
            testCase.prepareProcesses(1);

            testCase.verifyError(@() testCase.resolve("intel"), "FSAE:Replay:GPUUnavailable");

            testCase.verifyEqual(testCase.SeenEncoders, "h264_qsv");
            testCase.verifyProbesDisposed();
        end

        function forcedGpuDoesNotFallBackToCpu(testCase)
            testCase.prepareProcesses([1, 1, 1]);

            testCase.verifyError(@() testCase.resolve("gpu"), "FSAE:Replay:GPUUnavailable");

            testCase.verifyEqual(numel(testCase.SeenEncoders), 3);
            testCase.verifyProbesDisposed();
        end

        function timedOutProbeIsKilledBeforeTryingNextDevice(testCase)
            testCase.prepareProcesses([1, 0], [true, false]);

            encoder = testCase.resolve("auto");

            testCase.verifyEqual(encoder.Name, "h264_qsv");
            testCase.verifyCalled(withAnyInputs(testCase.Behaviors{1}.Kill));
            testCase.verifyProbesDisposed();
        end

        function cpuModeDoesNotStartAnyProbe(testCase)
            encoder = testCase.resolve("cpu");

            testCase.verifyFalse(encoder.UsingGPU);
            testCase.verifyEmpty(testCase.SeenEncoders);
        end
    end
    methods (Access = private)
        function prepareProcesses(testCase, exitCodes, timedOut)
            if nargin < 3, timedOut = false(size(exitCodes)); end
            for index = 1:numel(exitCodes)
                [process, behavior] = testCase.createMock( ...
                    AddedProperties = {'HasExited', 'ExitCode'}, ...
                    AddedMethods = {'WaitForExit', 'Kill', 'Dispose'});
                testCase.assignOutputsWhen(get(behavior.HasExited), ~timedOut(index));
                testCase.assignOutputsWhen(get(behavior.ExitCode), exitCodes(index));
                testCase.assignOutputsWhen(withAnyInputs(behavior.WaitForExit), ~timedOut(index));
                testCase.Processes{index} = process;
                testCase.Behaviors{index} = behavior;
            end
        end

        function encoder = resolve(testCase, mode)
            encoder = resolveRaceReplayEncoder(mode, testCase.Executable, [256, 256], ...
                ProcessStarter = @(executable, args) testCase.startProbe(executable, args));
        end

        function [process, errorTask] = startProbe(testCase, ~, args)
            testCase.SeenEncoders(end + 1) = args(find(args == "-c:v", 1) + 1);
            process = testCase.Processes{numel(testCase.SeenEncoders)};
            errorTask = struct("Result", "Test device unavailable");
        end

        function verifyProbesDisposed(testCase)
            for index = 1:numel(testCase.SeenEncoders)
                testCase.verifyCalled(withAnyInputs(testCase.Behaviors{index}.Dispose));
            end
        end
    end
end
