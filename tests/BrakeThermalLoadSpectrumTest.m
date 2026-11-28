classdef BrakeThermalLoadSpectrumTest < matlab.unittest.TestCase
    % Physics checks independent of the saved-track values.
    properties
        Folder
        File
    end
    methods (TestMethodSetup)
        function makeResult(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root,'scripts','reporting'));
            testCase.Folder=string(tempname);
            mkdir(testCase.Folder);
            testCase.File=fullfile(testCase.Folder,'result.mat');
            testCase.addTeardown(@() rmdir(testCase.Folder,'s'));
            result=struct('SchemaVersion',"1.0",'Time',[0;0.25;1],'Distance',[0;1;2],'Config',struct, ...
                'Meta',struct('Valid',true,'Completed',true));
            for name=["Track","Vehicle","Wheel","Tire","Powertrain", ...
                    "Battery","Driver","Actuator","Controller","Sensor"]
                result.(name)=struct;
            end
            result.Wheel.Speed=repmat([10,-10,0,5],3,1);
            result.Actuator.FrictionBrakeTorqueRequest=repmat([100,100,50,50],3,1);
            save(testCase.File,'result');
        end
    end
    methods (Test)
        function knownPowerAreaAndEnergy(testCase)
            s=extractBrakeThermalLoadSpectrum(testCase.File,OutputFolder=testCase.Folder, ...
                InnerDiameter_mm=100,OuterDiameter_mm=200,DiscHeatFraction=0.8, ...
                WheelSpeedSignGain_s=100,SavePlots=false);
            expectedPower=[1000,1000,0,250];
            expectedFlux=0.8*expectedPower/(2*pi/4*(0.2^2-0.1^2));
            testCase.verifyEqual(s.Summary.FrictionEnergy_kJ,expectedPower'/1000,'AbsTol',1e-12);
            testCase.verifyEqual(s.Summary.PeakHeatFlux_W_m2,expectedFlux','RelTol',1e-12);
            testCase.verifyEqual(s.TimeHistory.FR_SignedWheelBrakeTorque_Nm,repmat(100,3,1));
            testCase.verifyEqual(s.TimeHistory.FL_SignedWheelBrakeTorque_Nm,repmat(-100,3,1));
            testCase.verifyEqual(s.TimeHistory.RL_FrictionPower_W,zeros(3,1));
            testCase.verifyEqual(s.Metadata.ANSYSEnergyMaxAbsError_J,0,'AbsTol',1e-10);
            flux=readmatrix(fullfile(testCase.Folder,'FL_heat_flux_W_mm2.txt'));
            testCase.verifyEqual(flux(:,2),repmat(expectedFlux(1)/1e6,3,1),'RelTol',1e-12);
        end
        function lowSpeedDissipation(testCase)
            loaded=load(testCase.File); result=loaded.result;
            result.Wheel.Speed=repmat([0.1,-0.1,0,0.1],3,1);
            save(testCase.File,'result');
            s=extractBrakeThermalLoadSpectrum(testCase.File,OutputFolder=testCase.Folder,SavePlots=false);
            testCase.verifyEqual(s.Summary.FrictionEnergy_kJ,[10;10;0;5]*tanh(0.2)/1000,'AbsTol',1e-12);
        end
        function invalidHeatFractionFails(testCase)
            testCase.verifyError(@() extractBrakeThermalLoadSpectrum(testCase.File, ...
                DiscHeatFraction=1.1,SavePlots=false),'FSAE:BrakeSpectrum:HeatFraction');
        end
        function invalidAnnulusFails(testCase)
            testCase.verifyError(@() extractBrakeThermalLoadSpectrum(testCase.File, ...
                InnerDiameter_mm=200,OuterDiameter_mm=100,SavePlots=false),'FSAE:BrakeSpectrum:Diameter');
        end
        function changingHydraulicBiasFails(testCase)
            loaded=load(testCase.File); result=loaded.result;
            result.Actuator.FrictionBrakeTorqueRequest(2,1)=80;
            save(testCase.File,'result');
            testCase.verifyError(@() extractBrakeThermalLoadSpectrum(testCase.File, ...
                SavePlots=false),'FSAE:BrakeSpectrum:HydraulicBias');
        end
        function zeroStartupCleanupConservesEnergy(testCase)
            loaded=load(testCase.File); result=loaded.result;
            result.Time=[0;1e-30;1];
            result.Actuator.FrictionBrakeTorqueRequest(1:2,:)=0;
            save(testCase.File,'result');
            s=extractBrakeThermalLoadSpectrum(testCase.File,OutputFolder=testCase.Folder,SavePlots=false);
            testCase.verifyEqual(s.Metadata.RemovedZeroStartupPoints,1);
            testCase.verifyEqual(s.Metadata.ANSYSTableSampleCount,2);
            testCase.verifyEqual(s.Metadata.ANSYSEnergyMaxAbsError_J,0,'AbsTol',1e-10);
        end
        function disabledActuationAddsNoHeat(testCase)
            loaded=load(testCase.File); result=loaded.result;
            result.Actuator.EnableActuation=false(3,1);
            save(testCase.File,'result');
            s=extractBrakeThermalLoadSpectrum(testCase.File,OutputFolder=testCase.Folder,SavePlots=false);
            testCase.verifyEqual(s.Summary.DiscHeatEnergy_kJ,zeros(4,1));
        end
        function nearDuplicateUpdateRemainsDistinct(testCase)
            loaded=load(testCase.File); result=loaded.result;
            result.Time=[0;1;1+1e-14];
            result.Actuator.FrictionBrakeTorqueRequest(3,:)=0;
            save(testCase.File,'result');
            s=extractBrakeThermalLoadSpectrum(testCase.File,OutputFolder=testCase.Folder,SavePlots=false);
            flux=readmatrix(fullfile(testCase.Folder,'FL_heat_flux_W_mm2.txt'));
            testCase.verifyGreaterThanOrEqual(min(diff(flux(:,1))),0.99e-6);
            testCase.verifyEqual(s.Metadata.ANSYSShiftedTimePointCount,1);
            testCase.verifyLessThan(s.Metadata.ANSYSEnergyMaxRelativeError,1e-6);
            testCase.verifyEqual(flux(3,2),0);
        end
    end
end
