classdef P0RegressionTest < matlab.unittest.TestCase
    %P0REGRESSIONTEST Regression tests for P0 project audit fixes.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            folders = [ ...
                fullfile(projectRoot, "scripts", "initialization"), ...
                fullfile(projectRoot, "scripts", "simulation"), ...
                fullfile(projectRoot, "scripts", "track"), ...
                fullfile(projectRoot, "scripts", "tire"), ...
                fullfile(projectRoot, "scripts", "ggv"), ...
                fullfile(projectRoot, "scripts", "lap_time"), ...
                fullfile(projectRoot, "scripts", "path_tracking"), ...
                fullfile(projectRoot, "scripts", "torque_vectoring"), ...
                fullfile(projectRoot, "scripts", "unified_control"), ...
                fullfile(projectRoot, "scripts", "reporting"), ...
                fullfile(projectRoot, "scenarios", "Skidpad"), ...
                fullfile(projectRoot, "scenarios", "Acceleration"), ...
                fullfile(projectRoot, "scenarios", "Autocross"), ...
                fullfile(projectRoot, "scenarios", "Endurance"), ...
                fullfile(projectRoot, "scenarios", "FSG2026"), ...
                fullfile(projectRoot, "scenarios", "Braking"), ...
                fullfile(projectRoot, "simulation", "quasi_static", "plotting")];
            for folder = folders
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            end
        end
    end

    methods (Test, TestTags = {'Unit'})
        function testUpdateVehicleParametersSyncsControllerAliases(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            tempDir = string(tempname);
            mkdir(tempDir);
            testCase.addTeardown(@() rmdir(tempDir, "s"));
            dictPath = fullfile(tempDir, "VehicleData_p0_sync_test.sldd");
            copyfile(fullfile(projectRoot, "data", "VehicleData.sldd"), dictPath);

            catalog = listVehicleParameters(projectRoot, DictionaryPath = dictPath);
            massVal = catalog.Value(catalog.Path == "Vehicle.Mass") + 5.0;
            wheelbaseVal = catalog.Value(catalog.Path == "Vehicle.Wheelbase") + 0.02;
            trackFrontVal = catalog.Value(catalog.Path == "Vehicle.TrackFront") + 0.01;
            cgHeightVal = catalog.Value(catalog.Path == "Vehicle.CGHeight") + 0.01;
            changes = table( ...
                ["Vehicle.Mass"; "Vehicle.Wheelbase"; "Vehicle.TrackFront"; "Vehicle.CGHeight"], ...
                [massVal; wheelbaseVal; trackFrontVal; cgHeightVal], ...
                VariableNames = {'Path', 'Value'});
            updateVehicleParameters(changes, ProjectRoot = projectRoot, ...
                DictionaryPath = dictPath, CreateBackup = false);

            dictionary = Simulink.data.dictionary.open(dictPath);
            cleanup = onCleanup(@() close(dictionary));
            section = getSection(dictionary, "Design Data");

            testCase.verifyEqual(readScalar(section, "TorqueVectoringVehicleMass"), massVal, AbsTol = 1e-12);
            testCase.verifyEqual(readScalar(section, "TorqueVectoringWheelbase"), wheelbaseVal, AbsTol = 1e-12);
            testCase.verifyEqual(readScalar(section, "TorqueVectoringTrackFront"), trackFrontVal, AbsTol = 1e-12);

            testCase.verifyEqual(readScalar(section, "UnifiedControlVehicleMass"), massVal, AbsTol = 1e-12);
            testCase.verifyEqual(readScalar(section, "UnifiedControlWheelbase"), wheelbaseVal, AbsTol = 1e-12);
            testCase.verifyEqual(readScalar(section, "UnifiedControlTrackFront"), trackFrontVal, AbsTol = 1e-12);
            testCase.verifyEqual(readScalar(section, "UnifiedControlCGHeight"), cgHeightVal, AbsTol = 1e-12);
        end

        function testEnduranceFinishGateTimingIsValid(testCase)
            theta = linspace(0, 2 * pi, 401)';
            theta(end) = [];
            radius = 50.0;
            x = radius * sin(theta);
            y = radius * (1.0 - cos(theta));
            trackLength = 2 * pi * radius;
            track = struct( ...
                "Name", "SyntheticEndurance", ...
                "X", x, "Y", y, ...
                "Heading", theta, ...
                "Curvature", ones(size(theta)) / radius, ...
                "LeftHalfWidth", 3.0 * ones(size(theta)), ...
                "RightHalfWidth", 3.0 * ones(size(theta)), ...
                "Length", trackLength, ...
                "SampleDistance", trackLength / numel(theta), ...
                "IsClosed", true);
            scenario = struct("Event", "Endurance", "Track", track, "NumberOfLaps", 2);

            % Traverse 2 full laps plus a tiny overshoot, with projected EventDistance
            % slightly short of 2*trackLength due to sampling/truncation.
            t = linspace(0, 40, 801)';
            angle = linspace(0, 4 * pi + 0.01, 801)';
            eventDistance = linspace(0, 2 * trackLength - 0.25, 801)';
            result = struct( ...
                "Time", t, ...
                "Track", struct("EventDistance", eventDistance), ...
                "Vehicle", struct( ...
                    "X", radius * sin(angle), ...
                    "Y", radius * (1.0 - cos(angle)), ...
                    "Speed", 15.0 * ones(size(t))));

            metric = calculateLapSimulationEventMetric(result, scenario);
            testCase.verifyTrue(metric.IsValid);
            testCase.verifyEqual(metric.Distance, 2 * trackLength, AbsTol = 1e-9);
            testCase.verifyGreaterThan(metric.Time, 39.0);
            testCase.verifyLessThanOrEqual(metric.Time, 40.0);
        end

        function testCreateLapScenarioPreservesExactSampleDistance(testCase)
            tempDir = string(tempname);
            mkdir(tempDir);
            testCase.addTeardown(@() rmdir(tempDir, "s"));

            cfg = createLapSimulationConfig();
            cfg.Track.Name = "skidpad";
            cfg.Track.SampleDistance = 0.5;
            cfg.Track.UseSavedData = false;
            cfg.Track.DataFolder = tempDir;

            scenario = createLapScenario(cfg);
            track = scenario.Track;
            reconstructedLength = track.SampleDistance * (numel(track.X) - 1);

            testCase.verifyEqual(scenario.RequestedSampleDistance, 0.5, AbsTol = 1e-12);
            testCase.verifyEqual(reconstructedLength, track.Length, AbsTol = 1e-8);
        end

        function testSmallTorqueAndSpeedNotZeroedByPowerEpsilon(testCase)
            % TorqueVectoring: commonTorque = 0.5 N*m (< PowerEpsilon = 1.0 W)
            gearRatio = 10.0;
            gearEff = 0.95;
            radius = 0.2;
            desiredForce = 0.5 * 4 * gearRatio * gearEff / radius;
            [motorTorque, ~, ~, ~, ~, ~] = torqueVectoringAllocateWheelTorque( ...
                desiredForce, 0.0, 100 * ones(4, 1), false, true, true, ...
                radius, gearRatio, gearEff, 21.0, 2000.0, 0.95, ...
                80000.0, 40000.0, 1.2, 1.16, 400 * ones(4, 1), 1.0);
            testCase.verifyEqual(motorTorque, 0.5 * ones(4, 1), AbsTol = 1e-9);

            % UnifiedControlMixActuators: regen power limit active even when sum(motorSpeed) = 0.4 < 1.0
            [mixedTorque, ~, ~, ~, regenActive] = unifiedControlMixActuators( ...
                -500 * ones(4, 1), 0.1 * ones(4, 1), -20 * ones(4, 1), 20 * ones(4, 1), ...
                2000 * ones(4, 1), true, 1.0, 400 * ones(4, 1), ...
                0.2, 9.5, 0.95, 1.0);
            testCase.verifyTrue(regenActive);
            testCase.verifyGreaterThan(mixedTorque(1), -15.0);

            % MechanicalDriverBrakeBlend: small total brake capacity not distorted by PowerEpsilon=1.0
            p = struct("EnableRegen", false, "SOCUpperLimit", 0.95, ...
                "MotorTorqueLimit", 20.0, "TireRadius", 0.2, "GearProduct", 9.5, ...
                "InverterEfficiency", 0.95, "RegenPowerLimit", 30000.0, ...
                "PowerEpsilon", 1.0, "BrakeMaxTorque", 0.2 * ones(4, 1));
            [~, hydraulicFraction] = mechanicalDriverBrakeBlend(-2.0, 50 * ones(4, 1), 0.5, p);
            testCase.verifyEqual(hydraulicFraction, 2.0 * 0.2 / 0.8, AbsTol = 1e-12);
        end

        function testInfeasibleQPDoesNotCrash(testCase)
            p = struct( ...
                "TorqueRate", 0.0, ...
                "MotorTorqueLimit", 21.0, ...
                "MotorSpeedLimit", 2000.0, ...
                "EnableRegen", true, ...
                "SOCUpperLimit", 0.95, ...
                "GearProduct", 9.5, ...
                "TireRadius", 0.2, ...
                "BrakeMaxTorque", zeros(4, 1), ...
                "Mass", 320.0, ...
                "Gravity", 9.80665, ...
                "Wheelbase", 1.54, ...
                "CornerY", [0.6; -0.6; 0.58; -0.58], ...
                "ForceWeight", 1.0, ...
                "YawWeight", 4.0, ...
                "Regularization", 1e-4, ...
                "InverterEfficiency", 0.95, ...
                "DrivePowerLimit", 80000.0, ...
                "RegenPowerLimit", 40000.0, ...
                "PowerEpsilon", 1.0);
            % Unloaded wheels (capacity=0) while TorqueRate=0 forces previousCommand=20 -> infeasible QP
            a = mechanicalDriverAllocate([1000; 0], zeros(4, 1), 100 * ones(4, 1), ...
                20 * ones(4, 1), 0.5, 0.01, p);
            testCase.verifyLessThanOrEqual(a.ExitFlag, 0);
            testCase.verifyTrue(a.Limited);
            testCase.verifyEqual(a.MotorTorque, zeros(4, 1), AbsTol = 1e-12);
        end

        function testLowLoadFrictionCapAndUtilization(testCase)
            % Force below available (0.4 < 0.5 N) must NOT be scaled down
            [fx, fy, scale] = applyRoadGripAndLimit(0.4, 0.0, 0.5, 1.0, 1.0);
            testCase.verifyEqual(scale, 1.0, AbsTol = 1e-12);
            testCase.verifyEqual([fx, fy], [0.4, 0.0], AbsTol = 1e-12);

            % Force above available (0.8 > 0.5 N) must cap cleanly to 0.5 N
            [fx2, fy2, scale2] = applyRoadGripAndLimit(0.8, 0.0, 0.5, 1.0, 1.0);
            testCase.verifyEqual(scale2, 0.625, AbsTol = 1e-12);
            testCase.verifyEqual([fx2, fy2], [0.5, 0.0], AbsTol = 1e-12);

            % MF62 low-load utilization must match direct and codegen without 1.0 N floor distortion
            profile = getSelectedTireProfile();
            [~, ~, util] = evaluateTireMF62(0.12, 0.0, 0.0, 0.5, 1.0, 1.0, profile);
            testCase.verifyEqual(util, 1.0, AbsTol = 1e-9);
            input = [0.12 * ones(4, 1); zeros(4, 1); zeros(4, 1); ...
                0.5 * ones(4, 1); ones(4, 1); ones(4, 1)];
            out = evaluateTireMF62Codegen(input, serializeTireModelMFParameters(profile));
            testCase.verifyEqual(out(9:12), ones(4, 1), AbsTol = 1e-9);
        end

        function testSQPTrustCollapseReturnsNegativeFlag(testCase)
            % Discontinuous objective that never improves forces trust collapse
            [~, ~, flag] = solveMechanicalSparseSQP( ...
                @stagnantObjective, @inactiveConstraint, 0.0, -10.0, 10.0, ...
                MaximumIterations = 50);
            testCase.verifyLessThan(flag, 0);
        end

        function testClosedCourseQuasiDerivedSignalsNotDropped(testCase)
            n = 20;
            progress = linspace(0, 95, n)';
            speed = 10.0 + 3.0 * sin(linspace(0, 2 * pi, n)');
            time = linspace(0, 10, n + 1)'; % closed course has N+1 time samples
            curvature = 0.02 * ones(n, 1);
            ay = speed.^2 .* curvature;
            result = struct( ...
                "SpeedProfile", struct( ...
                    "Speed", speed, ...
                    "Time", time, ...
                    "ProgressS", progress, ...
                    "Curvature", curvature, ...
                    "LateralAcceleration", ay, ...
                    "CurvatureSpeedLimit", 20 * ones(n, 1)), ...
                "Track", struct( ...
                    "ReferenceSpeed", speed, ...
                    "LeftHalfWidth", 1.5 * ones(n, 1), ...
                    "RightHalfWidth", 1.5 * ones(n, 1)));

            items = deriveRacecarAnalysisSignals(result, "quasi_static");
            paths = items.Path;
            testCase.verifyTrue(ismember("Derived.LongitudinalAcceleration", paths));
            testCase.verifyTrue(ismember("Derived.LongitudinalG", paths));
            testCase.verifyTrue(ismember("Derived.PlanarAcceleration", paths));
            testCase.verifyTrue(ismember("Derived.LongitudinalJerk", paths));
            testCase.verifyTrue(ismember("Derived.LongitudinalPhase", paths));
            axData = items.Data{paths == "Derived.LongitudinalAcceleration"};
            segData = items.Data{paths == "Derived.SegmentTime"};
            testCase.verifyEqual(numel(axData), n);
            testCase.verifyEqual(numel(segData), n);
        end

        function testProductionDictionaryHasNoControllerAliasDrift(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            tempDir = string(tempname);
            mkdir(tempDir);
            testCase.addTeardown(@() rmdir(tempDir, "s"));
            dictPath = fullfile(tempDir, "VehicleData_p0_drift_check.sldd");
            copyfile(fullfile(projectRoot, "data", "VehicleData.sldd"), dictPath);

            dictionary = Simulink.data.dictionary.open(dictPath);
            cleanup = onCleanup(@() close(dictionary));
            discardGuard = onCleanup(@() discardChanges(dictionary));
            section = getSection(dictionary, "Design Data");

            entries = find(section);
            beforeValues = containers.Map();
            for index = 1:numel(entries)
                beforeValues(entries(index).Name) = getValue(entries(index));
            end

            updated = synchronizeVehicleDictionaryAliases(section);
            testCase.verifyNotEmpty(updated);
            for index = 1:numel(updated)
                aliasName = char(updated(index));
                testCase.verifyTrue(isKey(beforeValues, aliasName), ...
                    sprintf("Missing controller alias '%s' in VehicleData.sldd.", aliasName));
                expected = getValue(getEntry(section, aliasName));
                testCase.verifyEqual(beforeValues(aliasName), expected, ...
                    sprintf("Controller alias '%s' drifted from shared VehicleData.sldd group.", aliasName));
            end
            clear discardGuard cleanup
        end
    end
end

function val = readScalar(section, name)
entry = getValue(getEntry(section, char(name)));
if isa(entry, "Simulink.Parameter")
    val = double(entry.Value);
else
    val = double(entry);
end
end

function [cost, g] = stagnantObjective(x)
if x == 0
    cost = 0.0;
else
    cost = 100.0;
end
g = -1.0;
end

function [c, eq, jc, je] = inactiveConstraint(x)
c = -1.0;
eq = zeros(0, 1);
jc = sparse(numel(x), 1);
je = sparse(numel(x), 0);
end
