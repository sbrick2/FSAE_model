classdef BatteryPackVoltageTest < matlab.unittest.TestCase
    % Electrical behavior of the pack used by both vehicle plants.
    properties (SetAccess = private)
        Battery
    end
    methods (TestClassSetup)
        function loadPackData(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,'models','components')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'data')));
            dictionary = Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
            cleanup = onCleanup(@() close(dictionary));
            testCase.Battery = getValue(getEntry(getSection(dictionary,'Design Data'),'Battery'));
        end
    end
    methods (Test, TestTags = {'Integration'})
        function voltageAndSOCRespondToDriveAndRegen(testCase)
            out = testCase.simulatePack(0.9, ...
                [0;1;1.001;3;3.001;5;5.001;7;7.001;9], ...
                [0;0;40000;40000;0;0;-10000;-10000;0;0]);
            current = testCase.output(out,'BatteryCurrent');
            voltage = testCase.output(out,'TerminalVoltage');
            ocv = testCase.output(out,'OpenCircuitVoltage');
            power = testCase.output(out,'AllowedElectricalPower');
            soc = testCase.output(out,'BatterySOC');
            loss = testCase.output(out,'PowerLoss');
            drive = current.Data > 1;
            charge = current.Data < -1;
            testCase.verifyTrue(any(drive) && any(charge));
            testCase.verifyGreaterThan(max(voltage.Data)-min(voltage.Data),10);
            testCase.verifyLessThan(voltage.Data(drive),ocv.Data(drive));
            testCase.verifyGreaterThan(voltage.Data(charge),ocv.Data(charge));
            testCase.verifyEqual(voltage.Data.*current.Data,power.Data,AbsTol=1e-6);
            testCase.verifyEqual(ocv.Data.*current.Data-power.Data,loss.Data,AbsTol=1e-6);
            integratedSOC = 0.9-cumtrapz(current.Time,current.Data)/ ...
                (3600*testCase.Battery.PackCapacityAh.Value);
            testCase.verifyEqual(soc.Data,integratedSOC,AbsTol=3e-5);
        end
        function fullPackStartsAtMaximumOpenCircuitVoltage(testCase)
            out = testCase.simulatePack(1,[0;2],[0;0]);
            voltage = testCase.output(out,'TerminalVoltage');
            current = testCase.output(out,'BatteryCurrent');
            testCase.verifyEqual(voltage.Data, ...
                repmat(testCase.Battery.MaximumVoltage.Value,size(voltage.Data)),AbsTol=1e-6);
            testCase.verifyEqual(current.Data,zeros(size(current.Data)),AbsTol=1e-9);
        end
        function fullPackBlocksRegen(testCase)
            out = testCase.simulatePack(1,[0;2],[-10000;-10000]);
            power = testCase.output(out,'AllowedElectricalPower');
            clipped = testCase.output(out,'RegenPowerClipped');
            soc = testCase.output(out,'BatterySOC');
            testCase.verifyEqual(power.Data,zeros(size(power.Data)),AbsTol=1e-9);
            testCase.verifyTrue(all(clipped.Data));
            testCase.verifyEqual(soc.Data,ones(size(soc.Data)),AbsTol=1e-9);
        end
        function packEnforcesDischargeCurrentLimit(testCase)
            out = testCase.simulatePack(0.5,[0;2],[200000;200000]);
            current = testCase.output(out,'BatteryCurrent');
            power = testCase.output(out,'AllowedElectricalPower');
            clipped = testCase.output(out,'DrivePowerClipped');
            testCase.verifyLessThanOrEqual(current.Data, ...
                testCase.Battery.PackDischargeCurrentLimit.Value+1e-6);
            testCase.verifyGreaterThan(min(current.Data), ...
                testCase.Battery.PackDischargeCurrentLimit.Value-1e-6);
            testCase.verifyLessThanOrEqual(power.Data,testCase.Battery.PowerLimitDrive.Value);
            testCase.verifyTrue(all(clipped.Data));
        end
    end
    methods (Access = private)
        function signal = output(testCase,out,name)
            % Root output signal names are empty; identify their Outport blocks.
            for index = 1:out.yout.numElements
                element = out.yout{index};
                if endsWith(string(element.BlockPath.getBlock(1)),"/"+name)
                    signal = element.Values;
                    return
                end
            end
            testCase.assertFail("Missing battery output: "+name);
        end
        function out = simulatePack(testCase,initialSOC,time,power)
            battery = testCase.Battery;
            battery.InitialSOC.Value = initialSOC;
            requested = timeseries(power,time);
            requested = setinterpmethod(requested,'zoh');
            inputs = Simulink.SimulationData.Dataset;
            inputs = inputs.addElement(requested,'RequestedElectricalPower');
            in = Simulink.SimulationInput('BatteryPackModel');
            in = in.setVariable('Battery',battery);
            in = in.setExternalInput(inputs);
            in = in.setModelParameter(StopTime=string(time(end)), ...
                SaveOutput='on',OutputSaveName='yout',SaveFormat='Dataset', ...
                ReturnWorkspaceOutputs='on',SignalLogging='off', ...
                MaxStep='0.005',RelTol='1e-6');
            out = sim(in);
        end
    end
end
