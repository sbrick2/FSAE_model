classdef Batch3AuditRegressionTest < matlab.unittest.TestCase
    %BATCH3AUDITREGRESSIONTEST Regression tests for Batch 3 simulation, caching, UI, and model hardening.

    properties (Access = private)
        ProjectRoot (1, 1) string = ""
        TempRoot (1, 1) string = ""
    end

    methods (TestClassSetup)
        function addPaths(testCase)
            testCase.ProjectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            folders = [ ...
                fullfile(testCase.ProjectRoot, "scripts", "ggv"), ...
                fullfile(testCase.ProjectRoot, "scripts", "reporting"), ...
                fullfile(testCase.ProjectRoot, "scripts", "simulation"), ...
                fullfile(testCase.ProjectRoot, "scripts", "track"), ...
                fullfile(testCase.ProjectRoot, "scenarios", "Acceleration"), ...
                fullfile(testCase.ProjectRoot, "tests", "helpers")];
            for folder = folders
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            end
        end
    end

    methods (TestMethodSetup)
        function createTempFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.TempRoot = string(fixture.Folder);
        end
    end

    methods (Test)
        function accelerationEndpointIncludedForNonDivisibleSampleDistance(testCase)
            trackFolder = fullfile(testCase.TempRoot, "trackdata");
            mkdir(trackFolder);
            scenario = createPathTrackingAccelerationScenario( ...
                SampleDistance = 0.4, UseSavedData = false, DataFolder = trackFolder);

            testCase.verifyEqual(scenario.Track.Length, 75.0, AbsTol = 1e-9);
            testCase.verifyEqual(scenario.Track.X(end), 75.0, AbsTol = 1e-9);
        end

        function gggvCacheInvalidatesOnSuspensionGeometryChange(testCase)
            mkdir(fullfile(testCase.TempRoot, "scripts", "ggv"));
            mkdir(fullfile(testCase.TempRoot, "suspension_geometry"));
            writelines("function y = s1; y = 1; end", ...
                fullfile(testCase.TempRoot, "scripts", "ggv", "s1.m"));
            suspFile = fullfile(testCase.TempRoot, "suspension_geometry", "kin.m");
            writelines("function y = kin; y = 1; end", suspFile);

            before = createGGVCacheSignature(struct("Mass", 300), struct("Points", 5), ...
                ProjectRoot = testCase.TempRoot);
            writelines("function y = kin; y = 2; end", suspFile);
            after = createGGVCacheSignature(struct("Mass", 300), struct("Points", 5), ...
                ProjectRoot = testCase.TempRoot);

            testCase.verifyNotEqual(after, before);
        end

        function fingerprintSanitizesExternalAbsolutePaths(testCase)
            externalFolder = fullfile(testCase.TempRoot, "external_inputs");
            projectFolder = fullfile(testCase.TempRoot, "proj");
            mkdir(externalFolder);
            mkdir(projectFolder);
            extFile = fullfile(externalFolder, "secret_track.png");
            writelines("dummy", extFile);

            fp = fingerprintSimulationFiles(projectFolder, extFile);

            testCase.verifyNumElements(fp.Files, 1);
            testCase.verifyTrue(fp.Files.Exists);
            testCase.verifyEqual(fp.Files.Path, "<external>/secret_track.png");
        end

        function genericImageTrackDoesNotOverwriteTrackNameToHeFei(testCase)
            trackFolder = fullfile(testCase.TempRoot, "trackdata");
            mkdir(trackFolder);
            gray = true(200, 200);
            [yy, xx] = ndgrid(1:200, 1:200);
            ring = hypot(xx - 100, yy - 100);
            gray(abs(ring - 60) <= 2) = false;
            img = uint8(cat(3, gray, gray, gray) * 255);
            % extractTrackFromImage requires a red start marker when StartPoint is omitted.
            startMask = abs(xx - 100) <= 2 & abs(yy - 40) <= 2;
            r = img(:, :, 1); g = img(:, :, 2); b = img(:, :, 3);
            r(startMask) = 255; g(startMask) = 0; b(startMask) = 0;
            img(:, :, 1) = r; img(:, :, 2) = g; img(:, :, 3) = b;
            imgPath = fullfile(testCase.TempRoot, "custom_ring.png");
            imwrite(img, imgPath);

            track = loadOrCreatePathTrackingImageTrack("autocross", imgPath, ...
                SampleDistance = 1.0, ExtractionProfile = "generic", ...
                UseSavedData = false, DataFolder = trackFolder);

            testCase.verifyNotEqual(string(track.Name), "HeFei");
        end

        function signalInfoMatchesFullSignalLookup(testCase)
            result = createRaceReplayTestResult();
            paths = ["Time", "Vehicle.Speed", "Vehicle.Psi", "Wheel.SteerAngle", ...
                "Tire.FxWheel", "Powertrain.MotorSpeed", "Powertrain.MotorTorqueActual", ...
                "Battery.Power"];
            for p = paths
                [~, fullInfo] = getLapResultSignal(result, p);
                fastInfo = getLapResultSignalInfo(p);
                testCase.verifyEqual(fastInfo.DisplayName, fullInfo.DisplayName);
                testCase.verifyEqual(fastInfo.Unit, fullInfo.Unit);
                testCase.verifyEqual(fastInfo.SourceUnit, fullInfo.SourceUnit);
            end
        end

        function batteryPackModelDisablesZeroCrossingsOnAbsAndMinMax(testCase)
            mdlPath = fullfile(testCase.ProjectRoot, "models", "components", "BatteryPackModel.slx");
            load_system(mdlPath);
            cleanup = onCleanup(@() close_system("BatteryPackModel", 0));
            absBlocks = find_system("BatteryPackModel", "LookUnderMasks", "all", "BlockType", "Abs");
            mmBlocks = find_system("BatteryPackModel", "LookUnderMasks", "all", "BlockType", "MinMax");
            relopBlocks = find_system("BatteryPackModel", "LookUnderMasks", "all", "BlockType", "RelationalOperator");
            blocks = [absBlocks; mmBlocks; relopBlocks];
            testCase.verifyNotEmpty(blocks);
            for i = 1:numel(blocks)
                testCase.verifyEqual(string(get_param(blocks{i}, "ZeroCross")), "off");
            end
        end

        function headlessSaveFinalTrackViewClosesHiddenFigures(testCase)
            beforeFigs = findall(0, "Type", "figure");
            result = createRaceReplayTestResult();
            scenario = struct("Event", "autocross", "Track", result.Meta.Replay.Track);
            cfg = struct( ...
                "Visualization", struct("Enabled", false), ...
                "Output", struct( ...
                    "ResultsRoot", testCase.TempRoot, ...
                    "RunName", "headless_view", ...
                    "Overwrite", false, ...
                    "SaveRawSimulationOutput", false, ...
                    "SaveFinalTrackView", true));

            output = saveLapSimulationResults(result, scenario, cfg);
            afterFigs = findall(0, "Type", "figure");

            testCase.verifyTrue(isfile(output.FinalTrackViewFile));
            testCase.verifyLessThanOrEqual(numel(afterFigs), numel(beforeFigs));
        end
    end
end
