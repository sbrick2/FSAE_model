classdef AeroYawTest < matlab.unittest.TestCase
    %AEROYAWTEST Verify yaw-dependent CLA across the shared vehicle solvers.

    properties (TestParameter)
        yawCase = struct( ...
            'zero', struct('Angle', 0, 'CLA', 6.4, 'Speed', 20), ...
            'five', struct('Angle', 5, 'CLA', 5.5, 'Speed', 20), ...
            'ten', struct('Angle', 10, 'CLA', 5.3, 'Speed', 20), ...
            'negativeFive', struct('Angle', -5, 'CLA', 5.5, 'Speed', 20), ...
            'negativeTen', struct('Angle', -10, 'CLA', 5.3, 'Speed', 20), ...
            'firstMidpoint', struct('Angle', 2.5, 'CLA', 5.95, 'Speed', 20), ...
            'secondMidpoint', struct('Angle', 7.5, 'CLA', 5.4, 'Speed', 20), ...
            'beyondGrid', struct('Angle', 20, 'CLA', 5.3, 'Speed', 20), ...
            'lowSpeed', struct('Angle', 5, 'CLA', 5.5, 'Speed', 0.2))
        realization = struct( ...
            'design', [1.0, 0.48], ...
            'scaled', [0.5, 0.60], ...
            'noDownforce', [0.0, 0.48], ...
            'allRear', [0.7, 0.0], ...
            'allFront', [0.7, 1.0])
        invalidParameter = struct( ...
            'negativeBalance', struct('Path', "Aero.DownforceBalanceFront", ...
                'Value', -0.1, 'Error', "FSAE:VehicleParameters:BelowLowerBound"), ...
            'excessBalance', struct('Path', "Aero.DownforceBalanceFront", ...
                'Value', 1.1, 'Error', "FSAE:VehicleParameters:AboveUpperBound"), ...
            'negativeScale', struct('Path', "Aero.ClAScale", ...
                'Value', -0.1, 'Error', "FSAE:VehicleParameters:BelowLowerBound"), ...
            'derivedRear', struct('Path', "Aero.DownforceBalanceRear", ...
                'Value', 0.1, 'Error', "FSAE:VehicleParameters:DerivedParameter"))
    end

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'scripts', 'initialization')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'scripts', 'ggv')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'scripts', 'tire')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'models', 'components')));
        end
    end

    methods (Test)
        function testYawMatchesTimeDomainAndQuasiStatic(testCase, yawCase)
            aero = AeroYawTest.makeAero();
            inputs = [yawCase.Speed * cosd(yawCase.Angle), ...
                yawCase.Speed * sind(yawCase.Angle), 0, 0, 1.225];

            [timeDomain, quasiStatic] = AeroYawTest.evaluateSolvers(aero, inputs);

            q = 0.5 * 1.225 * yawCase.Speed^2;
            expected = q * yawCase.CLA * 0.7 * [0.48; 0.52];
            testCase.verifyEqual(timeDomain(3:4), expected, AbsTol = 1e-9);
            testCase.verifyEqual(quasiStatic, expected, AbsTol = 1e-9);
            testCase.verifyEqual(timeDomain(6), q, AbsTol = 1e-9);
        end

        function testScaleAndBalanceApplyImmediately(testCase, realization)
            aero = AeroYawTest.makeAero();
            aero.ClAScale.Value = realization(1);
            aero.DownforceBalanceFront.Value = realization(2);
            % Stale derived records must not override independent inputs.
            aero.ClAFront.Value = 12345;
            aero.ClARear.Value = 12345;
            aero.ClATotalYaw.Value = [12345, 12345, 12345];
            aero.YawDownforceScale.Value = [1, 1, 1];
            inputs = [20 * cosd(5), 20 * sind(5), 0, 0, 1.225];

            [timeDomain, quasiStatic] = AeroYawTest.evaluateSolvers(aero, inputs);

            total = 245 * 5.5 * realization(1);
            expected = total * [realization(2); 1 - realization(2)];
            testCase.verifyEqual(timeDomain(3:4), expected, AbsTol = 1e-9);
            testCase.verifyEqual(quasiStatic, expected, AbsTol = 1e-9);
            testCase.verifyEqual(sum(timeDomain(3:4)), total, AbsTol = 1e-9);
        end

        function testCrosswindDefinesYaw(testCase)
            aero = AeroYawTest.makeAero();
            inputs = [20, 0, 0, -20 * tand(5), 1.225];

            [timeDomain, quasiStatic] = AeroYawTest.evaluateSolvers(aero, inputs);

            q = 0.5 * 1.225 * (20 / cosd(5))^2;
            expected = q * 5.5 * 0.7 * [0.48; 0.52];
            testCase.verifyEqual(timeDomain(3:4), expected, AbsTol = 1e-9);
            testCase.verifyEqual(quasiStatic, expected, AbsTol = 1e-9);
        end

        function testZeroRelativeAirSpeedHasNoDownforce(testCase)
            aero = AeroYawTest.makeAero();

            [timeDomain, quasiStatic] = AeroYawTest.evaluateSolvers( ...
                aero, [20, 3, 20, 3, 1.225]);

            testCase.verifyEqual(timeDomain(3:4), zeros(2, 1), AbsTol = 1e-12);
            testCase.verifyEqual(quasiStatic, zeros(2, 1), AbsTol = 1e-12);
            testCase.verifyTrue(all(isfinite(timeDomain)));
        end

        function testParameterWriterUpdatesDerivedRecords(testCase)
            dictionaryPath = AeroYawTest.copyDictionary(testCase);
            before = AeroYawTest.readAero(dictionaryPath);
            design = before.ClADesignYaw.Value;
            changes = table(["Aero.ClAScale"; "Aero.DownforceBalanceFront"], ...
                [0.5; 0.6], VariableNames = {'Path', 'Value'});

            updateVehicleParameters(changes, DictionaryPath = dictionaryPath, ...
                CreateBackup = false);
            aero = AeroYawTest.readAero(dictionaryPath);

            testCase.verifyEqual(aero.ClATotalYaw.Value, design * 0.5, AbsTol = 1e-12);
            testCase.verifyEqual(aero.ClAFront.Value, design(1) * 0.5 * 0.6, AbsTol = 1e-12);
            testCase.verifyEqual(aero.ClARear.Value, design(1) * 0.5 * 0.4, AbsTol = 1e-12);
            testCase.verifyEqual(aero.DownforceBalanceRear.Value, 0.4, AbsTol = 1e-12);
        end

        function testYawDesignEditsReachBothSolvers(testCase)
            dictionaryPath = AeroYawTest.copyDictionary(testCase);
            changes = table(["Aero.ClADesignYaw0"; "Aero.ClADesignYaw5"; ...
                "Aero.ClADesignYaw10"], [7; 6; 5], VariableNames = {'Path', 'Value'});

            updateVehicleParameters(changes, DictionaryPath = dictionaryPath, ...
                CreateBackup = false);
            aero = AeroYawTest.readAero(dictionaryPath);
            [timeDomain, quasiStatic] = AeroYawTest.evaluateSolvers( ...
                aero, [20 * cosd(5), 20 * sind(5), 0, 0, 1.225]);

            expected = 245 * 6 * aero.ClAScale.Value * ...
                [aero.DownforceBalanceFront.Value; 1 - aero.DownforceBalanceFront.Value];
            testCase.verifyEqual(aero.ClADesignYaw.Value, [7, 6, 5]);
            testCase.verifyEqual(timeDomain(3:4), expected, AbsTol = 1e-9);
            testCase.verifyEqual(quasiStatic, expected, AbsTol = 1e-9);
        end

        function testInvalidParameterChangesAreRejected(testCase, invalidParameter)
            dictionaryPath = AeroYawTest.copyDictionary(testCase);
            original = AeroYawTest.readAero(dictionaryPath);
            changes = table(invalidParameter.Path, invalidParameter.Value, ...
                VariableNames = {'Path', 'Value'});

            testCase.verifyError(@() updateVehicleParameters(changes, ...
                DictionaryPath = dictionaryPath, CreateBackup = false), ...
                invalidParameter.Error);
            testCase.verifyEqual(AeroYawTest.readAero(dictionaryPath), original);
        end

        function testCatalogExposesIndependentAeroInputs(testCase)
            catalog = listVehicleParameters();
            sweepCatalog = listQuasiStaticSweepParameters();
            independent = ["Aero.ClAScale"; "Aero.DownforceBalanceFront"];
            designPoints = ["Aero.ClADesignYaw0"; "Aero.ClADesignYaw5"; "Aero.ClADesignYaw10"];
            derived = ["Aero.ClAFront"; "Aero.ClARear"; "Aero.DownforceBalanceRear"];

            testCase.verifyTrue(all(ismember(independent, catalog.Path)));
            testCase.verifyTrue(all(ismember(designPoints, catalog.Path)));
            testCase.verifyTrue(all(ismember(independent, sweepCatalog.Path)));
            testCase.verifyFalse(any(ismember(derived, catalog.Path)));
            testCase.verifyFalse(any(ismember(derived, sweepCatalog.Path)));
        end
    end

    methods (Static, Access = private)
        function aero = makeAero()
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            aero = AeroYawTest.readAero(fullfile(root, 'data', 'VehicleData.sldd'));
            aero.ClADesignYaw.Value = [6.4, 5.5, 5.3];
            aero.ClADesignYaw0.Value = 6.4;
            aero.ClADesignYaw5.Value = 5.5;
            aero.ClADesignYaw10.Value = 5.3;
            aero.YawAngleGrid.Value = [0, 5, 10];
            aero.ClAScale.Value = 0.7;
            aero.DownforceBalanceFront.Value = 0.48;
        end

        function [timeDomain, quasiStatic] = evaluateSolvers(aero, inputs)
            simulation = Simulink.SimulationInput('AeroModel');
            simulation = simulation.setVariable('Aero', aero);
            simulation = simulation.setModelParameter('StopTime', '0.01', ...
                'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
            signals = Simulink.SimulationData.Dataset;
            for index = 1:numel(inputs)
                signals = signals.addElement(timeseries( ...
                    [inputs(index); inputs(index)], [0; 0.01]));
            end
            simulation = simulation.setExternalInput(signals);
            output = sim(simulation);
            timeDomain = zeros(6, 1);
            for index = 1:6
                timeDomain(index) = output.yout.getElement(index).Values.Data(end);
            end

            parameters = createQuasiStaticVerificationParameters();
            parameters.Aero = aero;
            relative = inputs(1:2) - inputs(3:4);
            environment = struct('AirDensity', inputs(5), ...
                'WindVelocityBody', [0; -relative(2)]);
            config = createQuasiStaticConfiguration(parameters, ...
                TireProfile = getSelectedTireProfile(), Environment = environment, ...
                AllocationMode = "FAST", EnvelopePointCount = 12, ...
                KappaGrid = linspace(-0.4, 0.4, 11), ...
                AlphaGrid = linspace(-0.35, 0.35, 11));
            result = solveSteadyState(config, relative(1), [0, 0]);
            quasiStatic = [result.Aero.DownforceFront; result.Aero.DownforceRear];
        end

        function dictionaryPath = copyDictionary(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            dictionaryPath = fullfile(fixture.Folder, 'AeroYawVerification.sldd');
            copyfile(fullfile(root, 'data', 'VehicleData.sldd'), dictionaryPath);
        end

        function aero = readAero(dictionaryPath)
            dictionary = Simulink.data.dictionary.open(dictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            section = getSection(dictionary, 'Design Data');
            aero = getValue(getEntry(section, 'Aero'));
        end
    end
end
