classdef P1RegressionTest < matlab.unittest.TestCase
    %P1REGRESSIONTEST Regression tests for P1 project metadata, compression, and physics alignment.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            folders = [ ...
                fullfile(projectRoot, "scripts", "ggv"), ...
                fullfile(projectRoot, "scripts", "tire"), ...
                fullfile(projectRoot, "scripts", "path_tracking"), ...
                fullfile(projectRoot, "scripts", "unified_control"), ...
                fullfile(projectRoot, "scripts", "simulation"), ...
                fullfile(projectRoot, "suspension_geometry"), ...
                fullfile(projectRoot, "tests", "quasi_static")];
            for folder = folders
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            end
        end
    end

    methods (Test, TestTags = {'Unit'})
        function testQuasiStaticDerivesFiniteBrakeLimitFromWheelTorques(testCase)
            parameters = createQuasiStaticVerificationParameters();
            parameters.Brake = rmfield(parameters.Brake, "MaxTotalForce");

            config = createQuasiStaticConfiguration(parameters, ...
                TireProfile = getSelectedTireProfile(), TireModel = "MF62");

            expected = sum(parameters.Brake.MaxTorquePerWheel.Value) / ...
                parameters.Tire.EffectiveRadius.Value;
            testCase.verifyEqual(config.Brake.MaxTotalForce, expected, AbsTol = 1e-10);
        end

        function testQuasiStaticMapsWindVelocityGlobalToBody(testCase)
            parameters = createQuasiStaticVerificationParameters();
            env = struct("WindVelocityGlobal", [3.0; -4.0; 0.0]);

            config = createQuasiStaticConfiguration(parameters, ...
                TireProfile = getSelectedTireProfile(), TireModel = "MF62", ...
                Environment = env);

            testCase.verifyEqual(config.Environment.WindVelocityBody, [3.0; -4.0], AbsTol = 1e-12);
        end

        function testMotorTorqueFlagNotFalsePositiveAboveMotorSpeedLimit(testCase)
            parameters = createQuasiStaticVerificationParameters();
            config = createQuasiStaticConfiguration(parameters, ...
                TireProfile = getSelectedTireProfile(), TireModel = "MF62", ...
                AllocationMode = "FAST");
            overspeed = config.Powertrain.MotorSpeedLimit * ...
                config.Tire.EffectiveRadius / config.Powertrain.GearRatio + 5.0;

            result = solveSteadyState(config, overspeed, [-5.0, 0.0]);
            testCase.verifyTrue(result.ConstraintActive.MotorSpeed);
            testCase.verifyFalse(result.ConstraintActive.MotorTorque);
        end

        function testInfeasibleAndFeasibleSteadyStateResultsConcatenate(testCase)
            parameters = createQuasiStaticVerificationParameters();
            config = createQuasiStaticConfiguration(parameters, ...
                TireProfile = getSelectedTireProfile(), TireModel = "MF62", ...
                AllocationMode = "FAST");

            ok = solveSteadyState(config, 10.0, [0.0, 0.0]);
            bad = solveSteadyState(config, 10.0, [0.0, 500.0]);
            testCase.verifyTrue(ok.Feasible);
            testCase.verifyFalse(bad.Feasible);
            combined = [ok; bad];
            testCase.verifyEqual(numel(combined), 2);
        end

        function testAdaptiveLongitudinalBoundsIncludesGearEfficiencyAndZeroRateGuard(testCase)
            prediction = struct( ...
                "Mass", 300.0, "Gravity", 9.80665, "Wheelbase", 1.54, ...
                "CGHeight", 0.30, "StaticFront", 0.45, "RollFront", 0.55, ...
                "TrackFront", 1.20, "TrackRear", 1.16, "TireRadius", 0.20, ...
                "LowSpeedEpsilon", 0.1, "Friction", 1.5, ...
                "MinimumNormalLoad", 50.0, "GearRatio", 10.0, ...
                "GearProduct", 8.0, "TorqueRate", 0.0, ...
                "MotorTorqueLimit", 25.0, "MotorSpeedLimit", 2000.0, ...
                "SOCUpperLimit", 0.95, "InverterEfficiency", 0.95, ...
                "DrivePowerLimit", 80000.0, "RegenPowerLimit", 30000.0, ...
                "BrakeMaxTorque", 400 * ones(4, 1), "PowerEpsilon", 1.0);

            % elapsed=Inf with TorqueRate=0 must not produce NaN (0*Inf)
            [lo, hi] = adaptiveDriverLongitudinalBounds( ...
                25.0, 0.0, 0.0, 0.5, zeros(4, 1), Inf, prediction);
            testCase.verifyTrue(isfinite(lo) && isfinite(hi));

            % With TorqueRate > 0, GearEfficiency = 0.8 and InverterEfficiency = 0.95,
            % wheel power cannot exceed 80000 * 0.8 * 0.95 = 60800 W -> ax <= 60800 / (25 * 300)
            prediction.TorqueRate = 1000.0;
            [~, hiPowerLimited] = adaptiveDriverLongitudinalBounds( ...
                25.0, 0.0, 0.0, 0.5, zeros(4, 1), Inf, prediction);
            expectedUpperCap = (80000.0 * 0.8 * 0.95) / (25.0 * 300.0);
            testCase.verifyLessThanOrEqual(hiPowerLimited, expectedUpperCap + 1e-6);
        end

        function testBrakingTestDriverHonorsEnableRegenFalse(testCase)
            p = struct( ...
                "EnableRegen", true, ...
                "SOCUpperLimit", 0.95, "MotorTorqueLimit", 21.0, ...
                "TireRadius", 0.2, "GearProduct", 9.5, ...
                "InverterEfficiency", 0.95, "RegenPowerLimit", 30000.0, ...
                "PowerEpsilon", 1.0, "BrakeMaxTorque", 400 * ones(4, 1), ...
                "Mass", 320.0);
            cfg = struct("Prediction", p, "ControlSampleTime", 0.01, ...
                "TargetSpeed", 10.0, "StandstillSpeed", 0.1, ...
                "StandstillHoldTime", 1.0, "MaximumBrakePressure", 1e7, ...
                "EnableTC", false, "EnableRegen", false, "LaneHalfWidth", 2.0);
            driver = BrakingTestDriver();
            driver.Config = cfg;
            sensor = struct("PositionX", 50.0, "PositionY", 0.5, "Heading", 0.0, ...
                "LongitudinalSpeed", 15.0, "LateralSpeed", 0.0, ...
                "PoseValid", true, "PowertrainValid", true);
            powertrain = struct("MotorSpeed", 500 * ones(4, 1), "BatterySOC", 0.5);

            [cmd, dbg] = step(driver, struct(), sensor, powertrain, false);
            testCase.verifyEqual(cmd.MotorTorqueTargets, zeros(4, 1), AbsTol = 1e-12);
            testCase.verifyEqual(dbg.BoundaryMargin, 1.5, AbsTol = 1e-12);
        end

        function testSuspensionKinematicsDefaultRadiusMatchesWheelDimensions(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            example = readSuspensionHardpoints(fullfile(projectRoot, ...
                "suspension_geometry", "example_hardpoints.csv"));
            dims = suspensionWheelDimensions();
            solvedDefault = solveSuspensionKinematics(example.Points{1}, [-10; 0; 10]);
            solvedExplicit = solveSuspensionKinematics(example.Points{1}, [-10; 0; 10], ...
                dims.TireDiameter_mm / 2);
            testCase.verifyEqual(solvedDefault.Curves, solvedExplicit.Curves, AbsTol = 1e-12);
        end

        function testTopLevelModelsAreCompressedAndCompact(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            topModels = dir(fullfile(projectRoot, "models", "top", "*.slx"));
            testCase.verifyGreaterThanOrEqual(numel(topModels), 10);
            maxBytes = max([topModels.bytes]);
            % Each compressed top model should be well under 5 MB (was 26.07 MB uncompressed)
            testCase.verifyLessThan(maxBytes, 5 * 1024 * 1024);
        end
    end
end
