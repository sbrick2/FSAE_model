classdef P2RegressionTest < matlab.unittest.TestCase
    %P2REGRESSIONTEST Regression tests for P2 performance, codegen, numerical, replay, and reporting fixes.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            folders = [ ...
                fullfile(projectRoot, "scripts", "lap_time"), ...
                fullfile(projectRoot, "scripts", "reporting"), ...
                fullfile(projectRoot, "scripts", "tire"), ...
                fullfile(projectRoot, "scripts", "path_tracking"), ...
                fullfile(projectRoot, "scripts", "simulation"), ...
                fullfile(projectRoot, "apps")];
            for folder = folders
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            end
        end
    end

    methods (Test, TestTags = {'Unit'})
        function testOptimizedSpeedProfileMatchesBracketingSemantics(testCase)
            ggv = struct( ...
                "Speed", [0; 10; 20; 30], ...
                "LateralFraction", [-1; -0.5; 0; 0.5; 1], ...
                "AyPositive", [10; 11; 12; 13], ...
                "AyNegative", [10; 11; 12; 13], ...
                "AxMax", [0 4 8 4 0; 0 4 8 4 0; 0 3 6 3 0; 0 2 4 2 0], ...
                "AxMin", [0 -5 -10 -5 0; 0 -6 -12 -6 0; 0 -7 -14 -7 0; 0 -8 -16 -8 0]);
            n = 200;
            track = struct("Curvature", 0.02 * sin(linspace(0, 4 * pi, n)'), ...
                "SampleDistance", 1.0, "IsClosed", true);
            profile = calculateSpeedProfile(track, ggv);
            testCase.verifyTrue(profile.IsValid);
            testCase.verifyGreaterThan(profile.LapTime, 5.0);
            testCase.verifyTrue(all(isfinite(profile.Speed)));
        end

        function testSensorWheelSpeedUnitConversionAndDamperVelocityUnit(testCase)
            n = 5;
            result = struct( ...
                "Time", (0:n - 1)', ...
                "Sensor", struct("WheelSpeed", 2 * pi * ones(n, 4)), ...
                "Wheel", struct("DamperVelocity", 0.5 * ones(n, 4)));
            cfg = struct("Units", struct("Speed", "km/h", "RotationalSpeed", "rpm"));

            [wsData, wsInfo] = getLapResultSignal(result, "Sensor.WheelSpeed", cfg);
            testCase.verifyEqual(wsInfo.Unit, "rpm");
            testCase.verifyTrue(wsInfo.IsWheel);
            testCase.verifyEqual(wsData, 60.0 * ones(n, 4), AbsTol = 1e-10);

            [dvData, dvInfo] = getLapResultSignal(result, "Wheel.DamperVelocity", cfg);
            testCase.verifyEqual(dvInfo.Unit, "m/s");
            testCase.verifyEqual(dvData, 0.5 * ones(n, 4), AbsTol = 1e-12);
        end

        function testRawQuasiSignalLookupAvoidsDerivedFailure(testCase)
            result = struct( ...
                "SpeedProfile", struct("Speed", [5; 10; 15], "ProgressS", [0; 10; 20]), ...
                "Track", struct("X", [0; 10; 20], "Y", [0; 0; 0]));
            [data, info] = getRacecarAnalysisSignal(result, "quasi_static", "SpeedProfile.Speed");
            testCase.verifyEqual(data, [5; 10; 15], AbsTol = 1e-12);
            testCase.verifyEqual(info.Unit, "m/s");
        end

        function testRenderAnalysisTabsPreservesExistingChildrenOnError(testCase)
            fig = uifigure("Visible", "off");
            testCase.addTeardown(@() delete(fig));
            tg = uitabgroup(fig);
            existing = uitab(tg, "Title", "Existing");
            result = struct( ...
                "Time", [0; 1], ...
                "Vehicle", struct("Speed", [NaN; NaN]));
            testCase.verifyError(@() renderRacecarAnalysisTabs( ...
                tg, result, "time_domain", "line", "Time", "Vehicle.Speed"), ...
                "FSAE:Analysis:NoLineSamples");
            testCase.verifyTrue(isgraphics(existing));
            testCase.verifyEqual(numel(tg.Children), 1);
        end

        function testHeadingWrapAcrossPiSeamInActuatorStage(testCase)
            % Construct two nodes straddling +pi -> -pi heading wrap (delta = +0.2 rad)
            k = [0.02; 0.02];
            h = [pi - 0.1; -pi + 0.1];
            % Direct check of wrapped curvature vs unwrapped jump (~-6.08 rad)
            dh = atan2(sin(h(2) - h(1)), cos(h(2) - h(1)));
            testCase.verifyEqual(dh, 0.2, AbsTol = 1e-12);
            % Confirm mechanicalDriverActuatorStage runs cleanly with wrapped headings
            p = createMechanicalDriverTestParams();
            x = zeros(22, 1); x(5) = 10; x(6) = 0; x(17) = 0.8;
            xn = x; xn(6) = 10;
            z = [x; xn; zeros(6, 1); 1.0];
            [c, eq] = mechanicalDriverActuatorStage(z, k, h, [1.5; 1.5], [1.5; 1.5], p, 2, false);
            testCase.verifyTrue(all(isfinite(c)) && all(isfinite(eq)));
            % Heading error residual should stay small (no ~6.28 rad wrap explosion)
            testCase.verifyLessThan(abs(eq(2)), 2.0);
        end

        function testEmbeddedReplayViewCleansUpWhenParentPanelDestroyed(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            addpath(fullfile(projectRoot, "tests", "helpers"));
            addpath(fullfile(projectRoot, "scripts", "replay"));
            result = createRaceReplayTestResult();
            fig = uifigure("Visible", "off");
            testCase.addTeardown(@() delete(fig));
            panel = uipanel(fig);
            replay = FSAERaceReplayApp(result, Parent = panel, Visible = "off");
            testCase.verifyTrue(isvalid(replay));
            delete(panel);
            testCase.verifyFalse(isvalid(replay));
        end
    end
end

function p = createMechanicalDriverTestParams()
projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
dictionary = Simulink.data.dictionary.open(fullfile(projectRoot, "data", "VehicleData.sldd"));
cleanup = onCleanup(@() close(dictionary));
section = getSection(dictionary, "Design Data");
parameters = struct();
for group = ["Vehicle", "Tire", "Aero", "Powertrain", "Battery", "Brake", "Vehicle10DOFSuspension"]
    parameters.(char(group)) = getValue(getEntry(section, char(group)));
end
parameters = completeMechanicalDriverParameters(parameters, char(projectRoot));
environment = struct("Gravity", 9.80665, "RoadGripScale", ones(4, 1), ...
    "RoadMuLimit", inf(4, 1), "AirDensity", 1.225, "WindVelocityGlobal", zeros(3, 1));
cfg = createLapSimulationConfig();
p = configureMechanicalActuatorPrediction(parameters, environment, cfg.Driver);
end
