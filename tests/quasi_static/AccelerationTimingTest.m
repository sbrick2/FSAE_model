classdef AccelerationTimingTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts','simulation')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts','lap_time')));
        end
    end
    methods (Test)
        function physicalFinishAcceptsOneSampleProjectionShortfall(testCase)
            [result,scenario]=AccelerationTimingTest.inputs();
            metric=calculateLapSimulationEventMetric(result,scenario);
            result.Metrics.EventTiming=metric;

            testCase.verifyTrue(metric.IsValid);
            testCase.verifyEqual(metric.Time,3.5,AbsTol=1e-12);
            testCase.verifyEqual(metric.Distance,75,AbsTol=1e-12);
            testCase.verifyTrue(isLapSimulationComplete(result,scenario));
        end
        function stoppingBeforeFinishDoesNotComplete(testCase)
            [result,scenario]=AccelerationTimingTest.inputs();
            result.Vehicle.X=[0;74;74.9];
            metric=calculateLapSimulationEventMetric(result,scenario);
            testCase.verifyFalse(metric.IsValid);
        end
        function crossingOutsideFinishGateDoesNotComplete(testCase)
            [result,scenario]=AccelerationTimingTest.inputs();
            result.Vehicle.Y=[0;2;2];
            metric=calculateLapSimulationEventMetric(result,scenario);
            testCase.verifyFalse(metric.IsValid);
        end
        function autocrossKeepsPhysicalGateTiming(testCase)
            [result,scenario]=AccelerationTimingTest.inputs();
            scenario.Event="Autocross";
            metric=calculateLapSimulationEventMetric(result,scenario);
            testCase.verifyTrue(metric.IsValid);
            testCase.verifyEqual(metric.Time,3.5,AbsTol=1e-12);
        end
        function progressTimingRemainsAvailableWithoutPose(testCase)
            [result,scenario]=AccelerationTimingTest.inputs();
            result.Vehicle=rmfield(result.Vehicle,{'X','Y'});
            result.Time=(0:8)'*0.5;
            result.Track.EventDistance=(0:8)'*(75/8);
            result.Vehicle.Speed=20*ones(9,1);
            metric=calculateLapSimulationEventMetric(result,scenario);
            testCase.verifyTrue(metric.IsValid);
            testCase.verifyEqual(metric.Time,4,AbsTol=1e-12);
        end
    end
    methods (Static,Access=private)
        function [result,scenario]=inputs()
            track=struct('Length',75,'IsClosed',false,'SampleDistance',0.5, ...
                'X',[0;74.5;75],'Y',zeros(3,1), ...
                'LeftHalfWidth',1.5*ones(3,1),'RightHalfWidth',1.5*ones(3,1));
            scenario=struct('Event',"Acceleration",'Track',track,'NumberOfLaps',1);
            result=struct('Time',[0;3;4], ...
                'Track',struct('EventDistance',[0;74;74.5]), ...
                'Vehicle',struct('X',[0;74;76],'Y',zeros(3,1),'Speed',[0.01;20;20]));
        end
    end
end
