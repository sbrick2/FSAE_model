classdef GearRatioSpeedBoundaryTest < matlab.unittest.TestCase
    %GEARRATIOSPEEDBOUNDARYTEST Motor limits must survive GGV discretization.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, "scripts", "ggv")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, "scripts", "lap_time")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, "scripts", "tire")));
        end
    end

    methods (Test, TestTags = {'Unit'})
        function testSpeedGridResolvesBothSidesOfMotorCutoff(testCase)
            config = GearRatioSpeedBoundaryTest.makeConfig(15.5);

            [grid, limit] = createGGVSpeedGrid(config, 0:40);
            right = grid(find(grid > limit, 1));

            testCase.verifyTrue(all(ismember(0:40, grid)));
            testCase.verifyTrue(any(grid == limit));
            testCase.verifyLessThan(right - limit, 1.0e-5);
            testCase.verifyGreaterThan(right / config.Tire.EffectiveRadius * ...
                config.Powertrain.GearRatio, config.Powertrain.MotorSpeedLimit);
        end

        function testParallelLayerRequestStaysScalar(testCase)
            config = GearRatioSpeedBoundaryTest.makeConfig(15.5);

            grid = createGGVSpeedGrid(config, 27.0);

            testCase.verifyEqual(grid, 27.0);
        end

        function testOpenTrackDoesNotExceedOffGridMotorLimit(testCase)
            ggv = GearRatioSpeedBoundaryTest.makeGGV();
            ggv.PowertrainSpeedLimit = 7.3;
            track = struct("Curvature", zeros(151, 1), ...
                "SampleDistance", 0.5, "IsClosed", false);

            profile = calculateSpeedProfile(track, ggv, FinalSpeed = Inf);

            testCase.verifyTrue(profile.IsValid);
            testCase.verifyLessThanOrEqual(max(profile.Speed), 7.3);
            testCase.verifyEqual(profile.Speed(end), 7.3, AbsTol = 1.0e-12);
        end

        function testDistinctRatiosInOneSpeedBinGiveDistinctLapTimes(testCase)
            first = GearRatioSpeedBoundaryTest.makeGGV();
            second = first;
            first.PowertrainSpeedLimit = 418.8790204786391 / 15.1;
            second.PowertrainSpeedLimit = 418.8790204786391 / 15.5;
            track = struct("Curvature", zeros(40, 1), ...
                "SampleDistance", 1.0, "IsClosed", true);

            faster = calculateSpeedProfile(track, first);
            slower = calculateSpeedProfile(track, second);

            testCase.verifyGreaterThan(slower.LapTime, faster.LapTime);
            testCase.verifyEqual(slower.LapTime / faster.LapTime, ...
                15.5 / 15.1, AbsTol = 1.0e-12);
        end

        function testNoLapTimeJumpAcrossIntegerSpeedBoundary(testCase)
            first = GearRatioSpeedBoundaryTest.makeGGV();
            second = first;
            first.PowertrainSpeedLimit = 28.0 + 1.0e-6;
            second.PowertrainSpeedLimit = 28.0 - 1.0e-6;
            track = struct("Curvature", zeros(40, 1), ...
                "SampleDistance", 1.0, "IsClosed", true);

            before = calculateSpeedProfile(track, first);
            after = calculateSpeedProfile(track, second);

            testCase.verifyGreaterThan(after.LapTime, before.LapTime);
            testCase.verifyLessThan(after.LapTime - before.LapTime, 1.0e-6);
        end

        function testNegativeMaximumAccelerationRequiresCoastDown(testCase)
            ggv = GearRatioSpeedBoundaryTest.makeGGV();
            ggv.AxMax = -ones(2, 3);
            track = struct("Curvature", zeros(3, 1), ...
                "SampleDistance", 1.0, "IsClosed", false);

            profile = calculateSpeedProfile(track, ggv, ...
                InitialSpeed = 10.0, FinalSpeed = Inf);

            testCase.verifyEqual(profile.Speed, sqrt([100; 98; 96]), ...
                AbsTol = 1.0e-12);
        end
    end

    methods (Test, TestTags = {'Integration'})
        function testGeneratedGGVPreservesCutoffInCompactResults(testCase)
            parameters = createQuasiStaticVerificationParameters();
            config = createQuasiStaticConfiguration(parameters, ...
                TireProfile = getSelectedTireProfile(), ...
                AllocationMode = "FAST", EnvelopePointCount = 16, ...
                KappaGrid = linspace(-0.40, 0.40, 11), ...
                AlphaGrid = linspace(-0.35, 0.35, 11));

            ggv = generateGGV(config, SpeedGrid = [27.0, 28.0], ...
                LateralPointCount = 3, MaxBisectionIterations = 16);
            atLimit = find(ggv.Speed == ggv.PowertrainSpeedLimit, 1);
            compact = rmfield(ggv, "Config");
            track = struct("Curvature", zeros(40, 1), ...
                "SampleDistance", 1.0, "IsClosed", true);
            profile = calculateSpeedProfile(track, compact);

            testCase.verifyEqual(ggv.PowertrainSpeedLimit, 27.6, AbsTol = 1.0e-12);
            testCase.verifyTrue(all(ggv.PointFeasible, "all"));
            testCase.verifyGreaterThan(ggv.AxMax(atLimit, 2), 0.0);
            testCase.verifyLessThan(ggv.AxMax(atLimit + 1, 2), 0.0);
            testCase.verifyLessThanOrEqual(max(profile.Speed), ggv.PowertrainSpeedLimit);
        end
    end

    methods (Static, Access = private)
        function config = makeConfig(ratio)
            config = struct("Powertrain", struct( ...
                "MotorSpeedLimit", 20000.0 * 2.0 * pi / 60.0, ...
                "GearRatio", ratio), "Tire", struct("EffectiveRadius", 0.2));
        end

        function ggv = makeGGV()
            ggv = struct("Speed", [0.0; 40.0], ...
                "AyPositive", [20.0; 20.0], "AyNegative", [20.0; 20.0], ...
                "LateralFraction", [-1.0; 0.0; 1.0], ...
                "AxMax", 2.0 * ones(2, 3), "AxMin", -2.0 * ones(2, 3));
        end
    end
end
