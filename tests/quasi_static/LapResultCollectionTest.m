classdef LapResultCollectionTest < matlab.unittest.TestCase
    properties (TestParameter)
        repeatedLoopSampleDistance = struct('fine',0.1,'coarse',0.5)
        closedTrackLaps = struct('one',1,'two',2)
        closedTrackEvent = struct('endurance',"endurance",'autocross',"autocross")
        closedTrackEndpoint = struct('omitted',false,'duplicated',true)
    end
    methods (TestClassSetup)
        function addProjectPaths(testCase)
            projectRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "scripts", "simulation")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "scripts", "track")));
        end
    end

    methods (Test, TestTags = {'Unit'})
        function testFinishTruncatesDriverDebugWithVehicleSignals(testCase)
            [simulationOutput, scenario] = LapResultCollectionTest.makeInputs();

            result = collectLapSimulationResults(simulationOutput, scenario);

            testCase.verifyEqual(result.Time, [0.0; 1.0; 2.0]);
            testCase.verifyEqual(result.Vehicle.X, [0.0; 1.0; 2.0]);
            testCase.verifyEqual(result.SchemaVersion, "1.2");
            testCase.verifySize(result.DriverDebug.SafeSpeed, [3, 1]);
            testCase.verifySize(result.DriverDebug.PreviewBrakingDeceleration, [3, 1]);
            testCase.verifySize(result.DriverDebug.PreviewBrakingDistance, [3, 1]);
            testCase.verifySize(result.DriverDebug.PreviewBrakingTargetSpeed, [3, 1]);
            testCase.verifySize(result.DriverDebug.PreviewBrakingActive, [3, 1]);
        end
        function testDiscreteNumericSignalsRetainTheirHoldInterpolation(testCase)
            [out,scenario]=LapResultCollectionTest.makeInputs();
            step=timeseries([0;10],[0;2]);step=setinterpmethod(step,'zoh');
            ramp=timeseries([0;10],[0;2]);
            signal=out.yout.getElement(2);debug=signal.Values;
            debug.SafeSpeed=step;debug.PreviewBrakingDistance=ramp;
            out.yout=out.yout.setElement(2,LapResultCollectionTest.makeSignal('DriverDebug',debug));
            result=collectLapSimulationResults(out,scenario);
            testCase.verifyEqual(result.DriverDebug.SafeSpeed,[0;0;10]);
            testCase.verifyEqual(result.DriverDebug.PreviewBrakingDistance,[0;5;10]);
        end
        function testRepeatedLoopsKeepContinuousCourseProgress(testCase,repeatedLoopSampleDistance)
            [out,scenario,station]=LapResultCollectionTest.makeRepeatedLoopInputs(repeatedLoopSampleDistance);

            result=collectLapSimulationResults(out,scenario);

            testCase.verifyEqual(result.Track.EventDistance,station,AbsTol=1e-9);
            testCase.verifyLessThanOrEqual(max(diff(result.Track.EventDistance)), ...
                repeatedLoopSampleDistance+1e-9);
            testCase.verifyTrue(result.Metrics.EventTiming.IsValid);
            testCase.verifyEqual(result.Metrics.EventTiming.Time,out.tout(end),AbsTol=1e-9);
        end
        function testClosedTrackFinishesAtStartAfterRequestedLaps(testCase,closedTrackLaps,closedTrackEvent,closedTrackEndpoint)
            [out,scenario]=LapResultCollectionTest.makeClosedLoopInputs(closedTrackLaps,closedTrackEndpoint);
            scenario.Event=closedTrackEvent;

            result=collectLapSimulationResults(out,scenario);

            target=20*closedTrackLaps;
            testCase.verifyTrue(result.Metrics.EventTiming.IsValid);
            testCase.verifyEqual(result.Metrics.EventTiming.Time,target,AbsTol=1e-9);
            testCase.verifyGreaterThanOrEqual(result.Track.EventDistance(end),target);
            testCase.verifyGreaterThanOrEqual(result.Time(end),target);
            testCase.verifyLessThanOrEqual(result.Time(end),target+0.25);
        end
    end

    methods (Static, Access = private)
        function [out,scenario]=makeClosedLoopInputs(laps,duplicateEndpoint)
            source=(0:0.5:19.5)';radius=20/(2*pi);angle=source/radius;
            track=struct('X',radius*sin(angle),'Y',radius*(1-cos(angle)), ...
                'Heading',angle,'Curvature',ones(size(source))/radius, ...
                'ReferenceSpeed',ones(size(source)),'LeftHalfWidth',ones(size(source)), ...
                'RightHalfWidth',ones(size(source)),'SampleDistance',0.5, ...
                'Length',20,'IsClosed',true);
            if duplicateEndpoint
                fields={'X','Y','Heading','Curvature','ReferenceSpeed','LeftHalfWidth','RightHalfWidth'};
                for k=1:numel(fields),track.(fields{k})(end+1)=track.(fields{k})(1);end
                track.Heading(end)=2*pi;
            end
            time=(0:0.25:(20*laps+5))';phase=time/radius;
            vehicle=struct('X',timeseries(radius*sin(phase),time), ...
                'Y',timeseries(radius*(1-cos(phase)),time),'Psi',timeseries(phase,time), ...
                'Ux',timeseries(ones(size(time)),time),'Uy',timeseries(zeros(size(time)),time));
            dataset=Simulink.SimulationData.Dataset;
            dataset=dataset.addElement(LapResultCollectionTest.makeSignal('VehicleState',vehicle));
            out=Simulink.SimulationOutput;out.tout=time;out.yout=dataset;
            scenario=struct('Track',track,'NumberOfLaps',laps,'Event','endurance','ID','closed_laps');
        end
        function [out,scenario,station]=makeRepeatedLoopInputs(sampleDistance)
            radius=8.625;count=round(2*pi*radius/sampleDistance);
            angle=(0:count-1)'*(2*pi/count);
            entry=(-10:sampleDistance:-sampleDistance)';
            exit=(0:sampleDistance:10)';
            x=[radius*ones(size(entry));repmat(radius*cos(angle),2,1);radius*ones(size(exit))];
            y=[entry;repmat(radius*sin(angle),2,1);exit];
            heading=[pi/2*ones(size(entry));repmat(angle+pi/2,2,1);pi/2*ones(size(exit))];
            station=(0:numel(x)-1)'*sampleDistance;time=station/5;
            track=struct('X',x,'Y',y,'Heading',heading,'Curvature',zeros(size(x)), ...
                'ReferenceSpeed',5*ones(size(x)),'LeftHalfWidth',ones(size(x)), ...
                'RightHalfWidth',ones(size(x)),'SampleDistance',sampleDistance, ...
                'Length',station(end),'IsClosed',false);
            vehicle=struct('X',timeseries(x,time),'Y',timeseries(y,time), ...
                'Psi',timeseries(heading,time),'Ux',timeseries(5*ones(size(x)),time), ...
                'Uy',timeseries(zeros(size(x)),time));
            dataset=Simulink.SimulationData.Dataset;
            dataset=dataset.addElement(LapResultCollectionTest.makeSignal('VehicleState',vehicle));
            out=Simulink.SimulationOutput;out.tout=time;out.yout=dataset;
            scenario=struct('Track',track,'NumberOfLaps',1,'Event','endurance','ID','repeated_loops');
        end
        function [out, scenario] = makeInputs()
            time = (0.0:4.0).';
            zeroSignal = timeseries(zeros(5, 1), time);
            vehicle = struct("X", timeseries(time, time), "Y", zeroSignal, ...
                "Psi", zeroSignal, "Ux", timeseries(ones(5, 1), time), ...
                "Uy", zeroSignal);
            debug = struct("SafeSpeed", timeseries(3.0 * ones(5, 1), time), ...
                "PreviewBrakingDeceleration", zeroSignal, ...
                "PreviewBrakingDistance", zeroSignal, ...
                "PreviewBrakingTargetSpeed", zeroSignal, ...
                "PreviewBrakingActive", timeseries(false(5, 1), time));
            dataset = Simulink.SimulationData.Dataset;
            dataset = dataset.addElement( ...
                LapResultCollectionTest.makeSignal("VehicleState", vehicle));
            dataset = dataset.addElement( ...
                LapResultCollectionTest.makeSignal("DriverDebug", debug));
            out = Simulink.SimulationOutput;
            out.tout = time;
            out.yout = dataset;
            track = struct("X", [0.0; 1.0; 2.0], "Y", zeros(3, 1), ...
                "Heading", zeros(3, 1), "Curvature", zeros(3, 1), ...
                "ReferenceSpeed", 3.0 * ones(3, 1), ...
                "LeftHalfWidth", ones(3, 1), "RightHalfWidth", ones(3, 1), ...
                "SampleDistance", 1.0, "Length", 2.0, "IsClosed", false);
            scenario = struct("Track", track, "NumberOfLaps", 1, ...
                "Event", "autocross", "ID", "synthetic_finish");
        end

        function signal = makeSignal(name, values)
            signal = Simulink.SimulationData.Signal;
            signal.Name = char(name);
            signal.BlockPath = Simulink.SimulationData.BlockPath( ...
                char("synthetic/" + name));
            signal.Values = values;
        end
    end
end
