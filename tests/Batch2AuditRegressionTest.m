classdef Batch2AuditRegressionTest < matlab.unittest.TestCase
    %BATCH2AUDITREGRESSIONTEST Regression tests for Batch 2 SLDD slimming, parameter sync, and physics consistency.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "scripts", "tire")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "scripts", "initialization")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "scripts", "ggv")));
        end
    end

    methods (Test)
        function testVehicleDataDictionaryIsSlimAndExcludesTireDatabase(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            ddPath = fullfile(projectRoot, "data", "VehicleData.sldd");
            info = dir(ddPath);
            testCase.verifyLessThan(info.bytes, 1.0 * 1024 * 1024);

            dictionary = Simulink.data.dictionary.open(ddPath);
            cleanup = onCleanup(@() close(dictionary));
            section = getSection(dictionary, "Design Data");
            testCase.verifyFalse(exist(section, "TireDatabase"));

            db = loadTireDatabase();
            testCase.verifyGreaterThanOrEqual(numel(db.Profiles), 37);
        end

        function testUpdateVehicleParametersSyncs10DOFSuspensionAndBrakeMaxTorque(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            tempFixture = testCase.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture);
            tmpSldd = fullfile(string(tempFixture.Folder), "VehicleData_batch2_test.sldd");
            copyfile(fullfile(projectRoot, "data", "VehicleData.sldd"), tmpSldd);

            changes = table( ...
                ["Vehicle.Mass"; "Vehicle.CGToFrontAxle"; "Brake.MaxPressure"], ...
                [300.0; 0.77; 6.0e6], ...
                VariableNames = ["Path", "Value"]);
            updateVehicleParameters(changes, DictionaryPath = tmpSldd, CreateBackup = false);

            dictionary = Simulink.data.dictionary.open(tmpSldd);
            cleanup = onCleanup(@() close(dictionary));
            sec = getSection(dictionary, "Design Data");
            susp = getValue(getEntry(sec, "Vehicle10DOFSuspension"));
            br = getValue(getEntry(sec, "Brake"));
            tvBrake = getValue(getEntry(sec, "TorqueVectoringBrakeMaxTorque"));
            ucBrake = getValue(getEntry(sec, "UnifiedControlBrakeMaxTorque"));
            simGrp = getValue(getEntry(sec, "Simulation"));

            testCase.verifyEqual(susp.Mass, 300.0, AbsTol = 1e-9);
            testCase.verifyEqual(susp.CGToFrontAxle, 0.77, AbsTol = 1e-9);
            testCase.verifyEqual(sum(susp.StaticNormalLoad), 300.0 * simGrp.Gravity.Value, AbsTol = 1e-6);
            testCase.verifyEqual(susp.StaticNormalLoad(1), susp.StaticNormalLoad(3), AbsTol = 1e-6);

            expectedFront = 6.0e6 * br.TorquePerPressureFront.Value;
            testCase.verifyEqual(br.MaxTorquePerWheel.Value(1), expectedFront, AbsTol = 1e-6);
            testCase.verifyEqual(double(tvBrake.Value(:)), double(br.MaxTorquePerWheel.Value(:)), AbsTol = 1e-6);
            testCase.verifyEqual(double(ucBrake.Value(:)), double(br.MaxTorquePerWheel.Value(:)), AbsTol = 1e-6);
        end

        function testTTCMapLowLoadScalesSmoothlyToZero(testCase)
            db = loadTireDatabase();
            names = string({db.Profiles.Name});
            profile = db.Profiles(names == "Round9_43100_R20_Rim7");

            fz = [0.0, 1.0, 50.0, 100.0, 500.0];
            alpha = 0.12 * ones(size(fz));
            kappa = zeros(size(fz));
            camber = zeros(size(fz));
            [fx, fy] = evaluateTTCMap(kappa, alpha, camber, fz, 1.0, Inf, profile);
            testCase.verifyEqual([fx(1), fy(1)], [0.0, 0.0], AbsTol = 1e-12);
            muEq = hypot(fx(2:end), fy(2:end)) ./ fz(2:end);
            testCase.verifyLessThan(max(muEq), 5.0);

            inCg = [0.0; 0.0; 0.0; 0.0; 0.12; 0.12; 0.12; 0.12; ...
                zeros(4, 1); 0.0; 1.0; 50.0; 500.0; ones(4, 1); inf(4, 1)];
            m = profile.Map;
            outCg = evaluateTTCMapCodegen(inCg, m.Points, m.Forces, m.Scale, ...
                m.LowerBound, m.UpperBound, profile.InputPressurePa);
            testCase.verifyEqual(outCg(1), 0.0, AbsTol = 1e-12);
            testCase.verifyEqual(outCg(5), 0.0, AbsTol = 1e-12);
            testCase.verifyLessThan(hypot(outCg(2), outCg(6)), 5.0);
        end

        function testTTCMapFullProfileGeneratesGGVEnvelopeAndPureLateralRejects(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            dictionary = Simulink.data.dictionary.open( ...
                fullfile(projectRoot, "data", "VehicleData.sldd"));
            cleanup = onCleanup(@() close(dictionary));
            sec = getSection(dictionary, "Design Data");
            parameters = struct();
            for g = ["Vehicle", "Tire", "Aero", "Powertrain", "Battery", "Brake", "Simulation", "Vehicle10DOFSuspension"]
                parameters.(g) = getValue(getEntry(sec, g));
            end
            db = loadTireDatabase();
            names = string({db.Profiles.Name});

            fullProfile = db.Profiles(names == "Round9_43100_R20_Rim7");
            cfgFull = createQuasiStaticConfiguration(parameters, ...
                TireProfile = fullProfile, TireModel = "TTCMap");
            env = evaluateTireEnvelopeMF62(cfgFull, 750 * ones(4, 1), ...
                ones(4, 1), inf(4, 1), zeros(4, 1));
            testCase.verifyGreaterThan(env(1).FxMax, 500.0);
            testCase.verifyGreaterThan(env(1).FyMax, 500.0);

            latOnlyProfile = db.Profiles(names == "Round9_43075_R20_Rim7");
            cfgLat = createQuasiStaticConfiguration(parameters, ...
                TireProfile = latOnlyProfile, TireModel = "TTCMap");
            testCase.verifyError(@() evaluateTireEnvelopeMF62(cfgLat, ...
                750 * ones(4, 1), ones(4, 1), inf(4, 1), zeros(4, 1)), ...
                "FSAE:QuasiStatic:TireEnvelope");
        end

        function testPowertrainModelRegenGearEfficiencyDirection(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            dictionary = Simulink.data.dictionary.open( ...
                fullfile(projectRoot, "data", "VehicleData.sldd"));
            cleanup = onCleanup(@() close(dictionary));
            pt = getValue(getEntry(getSection(dictionary, "Design Data"), "Powertrain"));
            G = pt.GearRatio.Value;
            eta = pt.GearEfficiency.Value;

            load_system("PowertrainModel");
            mdlCleanup = onCleanup(@() close_system("PowertrainModel", 0));

            % External root-port inputs via Dataset (5 Inports: [4, 4, 1, 1, 1])
            t = [0; 0.05];
            dsDrive = Simulink.SimulationData.Dataset;
            dsDrive = dsDrive.addElement(timeseries(repmat(10 * ones(1, 4), 2, 1), t));
            dsDrive = dsDrive.addElement(timeseries(repmat(50 * ones(1, 4), 2, 1), t));
            dsDrive = dsDrive.addElement(timeseries(ones(2, 1), t));
            dsDrive = dsDrive.addElement(timeseries(ones(2, 1), t));
            dsDrive = dsDrive.addElement(timeseries(ones(2, 1), t));
            inD = Simulink.SimulationInput("PowertrainModel");
            inD = inD.setExternalInput(dsDrive);
            inD = inD.setModelParameter("StopTime", "0.05", "SaveOutput", "on", "OutputSaveName", "yout");
            outD = sim(inD);
            rawD = squeeze(outD.yout.getElement(1).Values.Data);
            if size(rawD, 1) ~= 4, rawD = rawD.'; end
            wDrive = rawD(:, end);
            testCase.verifyEqual(wDrive(:), 10 * G * eta * ones(4, 1), AbsTol = 1e-6);

            dsRegen = Simulink.SimulationData.Dataset;
            dsRegen = dsRegen.addElement(timeseries(repmat(-10 * ones(1, 4), 2, 1), t));
            dsRegen = dsRegen.addElement(timeseries(repmat(50 * ones(1, 4), 2, 1), t));
            dsRegen = dsRegen.addElement(timeseries(ones(2, 1), t));
            dsRegen = dsRegen.addElement(timeseries(ones(2, 1), t));
            dsRegen = dsRegen.addElement(timeseries(ones(2, 1), t));
            inR = Simulink.SimulationInput("PowertrainModel");
            inR = inR.setExternalInput(dsRegen);
            inR = inR.setModelParameter("StopTime", "0.05", "SaveOutput", "on", "OutputSaveName", "yout");
            outR = sim(inR);
            rawR = squeeze(outR.yout.getElement(1).Values.Data);
            if size(rawR, 1) ~= 4, rawR = rawR.'; end
            wRegen = rawR(:, end);
            testCase.verifyEqual(wRegen(:), -10 * G / eta * ones(4, 1), AbsTol = 1e-6);
        end

        function testVehiclePlant10DOFHasNoLoadTransferReference(testCase)
            load_system("VehiclePlant10DOF");
            cleanup = onCleanup(@() close_system("VehiclePlant10DOF", 0));
            refs = string(find_mdlrefs("VehiclePlant10DOF", ...
                'MatchFilter', @Simulink.match.internal.filterOutInactiveVariantSubsystemChoices));
            testCase.verifyFalse(any(refs == "LoadTransferModel"));
        end
    end
end
