classdef AdaptiveAutocrossDriverStepTest < matlab.unittest.TestCase
    % Regression tests for reachable speed and joint dynamic tracking.
    properties
        Config
    end
    methods (TestClassSetup)
        function initialize(testCase)
            initProject();
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            dictionary = Simulink.data.dictionary.open(fullfile(root, 'data', 'VehicleData.sldd'));
            cleanup=onCleanup(@()close(dictionary));
            section=getSection(dictionary,'Design Data');
            parameters=struct;
            for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake"]
                parameters.(group)=getValue(getEntry(section,group));
            end
            runConfig=createLapSimulationConfig();
            environment=struct('Gravity',9.80665,'RoadGripScale',ones(4,1), ...
                'RoadMuLimit',Inf(4,1));
            testCase.Config=createAdaptiveDriverConfig( ...
                runConfig.Driver,parameters,environment,1);
        end
    end
    methods (Test, TestTags={'Unit'})
        function negativeProfileGradientProducesBraking(testCase)
            track=testCase.makeTrack(0);
            track.ReferenceSpeed=sqrt(max(25,225-12*(0:79).'));
            sensor=testCase.makeSensor(track,track.ReferenceSpeed(11));
            [command,~,debug]=fsaeAdaptiveAutocrossDriverStep( ...
                track,sensor,testCase.makeState(),testCase.Config);
            testCase.verifyLessThan(command.LongitudinalAccelerationRequest,0);
            testCase.verifyGreaterThan(command.BrakePressureRequest,0);
            testCase.verifyTrue(debug.PreviewBrakingActive);
            testCase.verifyLessThanOrEqual(debug.SafeSpeed,sensor.LongitudinalSpeed);
        end
        function futureSlowCornerCreatesReachableCurrentCeiling(testCase)
            track=testCase.makeTrack(0);
            track.ReferenceSpeed(17:end)=5;
            sensor=testCase.makeSensor(track,12);
            [command,~,debug]=fsaeAdaptiveAutocrossDriverStep( ...
                track,sensor,testCase.makeState(),testCase.Config);
            testCase.verifyLessThan(debug.SafeSpeed,sensor.LongitudinalSpeed);
            testCase.verifyLessThan(command.LongitudinalAccelerationRequest,0);
            testCase.verifyGreaterThan(debug.PreviewBrakingDistance,0);
        end
        function excessiveYawChangesSteeringAtSamePose(testCase)
            track=testCase.makeTrack(0.08);
            steady=testCase.makeSensor(track,10);
            steady.YawRate=0.8;
            rotating=steady;
            rotating.YawRate=1.5;
            state=testCase.makeState();
            state.PreviousSteering=atan(testCase.Config.Wheelbase*0.08);
            config=testCase.Config;
            config.MaximumSteeringRate=100;
            steadyCommand=fsaeAdaptiveAutocrossDriverStep(track,steady,state,config);
            rotatingCommand=fsaeAdaptiveAutocrossDriverStep(track,rotating,state,config);
            testCase.verifyLessThan(rotatingCommand.SteeringRackAngleRequest, ...
                steadyCommand.SteeringRackAngleRequest);
        end
        function sideslipChangesSteeringAtSamePose(testCase)
            track=testCase.makeTrack(0);
            steady=testCase.makeSensor(track,10);
            sliding=steady;
            sliding.LateralSpeed=1.5;
            state=testCase.makeState();
            centered=fsaeAdaptiveAutocrossDriverStep(track,steady,state,testCase.Config);
            recovery=fsaeAdaptiveAutocrossDriverStep(track,sliding,state,testCase.Config);
            testCase.verifyGreaterThan(abs(recovery.SteeringRackAngleRequest- ...
                centered.SteeringRackAngleRequest),1e-3);
        end
        function steeringRateAndAngleRemainExecutable(testCase)
            track=testCase.makeTrack(0.2);
            sensor=testCase.makeSensor(track,7);
            [command,next]=fsaeAdaptiveAutocrossDriverStep( ...
                track,sensor,testCase.makeState(),testCase.Config);
            testCase.verifyLessThanOrEqual(abs(command.SteeringRackAngleRequest), ...
                testCase.Config.MaximumSteeringRate*testCase.Config.ControlSampleTime+1e-12);
            testCase.verifyLessThanOrEqual(abs(command.SteeringRackAngleRequest), ...
                testCase.Config.MaximumSteeringAngle);
            testCase.verifySize(next.PredictiveControls,[2,16]);
            testCase.verifyTrue(all(isfinite(next.PredictiveControls(:))));
        end
        function lowLoadBrakeGateHasNoArtificialDecelerationFloor(testCase)
            p=testCase.Config.Prediction;
            [noRegen,~,loads]=adaptiveDriverLongitudinalBounds(12,0,19, ...
                1,zeros(4,1),Inf,p);
            withRegen=adaptiveDriverLongitudinalBounds(12,0,19, ...
                0.8,zeros(4,1),Inf,p);
            testCase.verifyLessThan(min(loads),p.MinimumNormalLoad);
            testCase.verifyGreaterThan(max(loads),p.MinimumNormalLoad);
            testCase.verifyLessThan(noRegen,0);
            testCase.verifyLessThanOrEqual(withRegen,noRegen+1e-9);
            pZero=p; pZero.Friction=0;
            [zeroGripNoRegen,~]=adaptiveDriverLongitudinalBounds(12,0,0, ...
                1,zeros(4,1),Inf,pZero);
            testCase.verifyEqual(zeroGripNoRegen,0,AbsTol=1e-12);
        end
        function torqueSlewRestrictsImmediateDriveCapability(testCase)
            p=testCase.Config.Prediction;
            [~,immediate]=adaptiveDriverLongitudinalBounds(10,0,0, ...
                1,zeros(4,1),0.005,p);
            [~,settled]=adaptiveDriverLongitudinalBounds(10,0,0, ...
                1,zeros(4,1),Inf,p);
            testCase.verifyLessThan(immediate,settled);
            testCase.verifyGreaterThan(immediate,0);
        end
        function offsetPathUsesPhysicalBoundaryClearance(testCase)
            track=testCase.makeTrack(0);
            track.ReferencePathValid=true;
            track.ReferenceY(:)=0.4;
            powertrain=struct('BatterySOC',1,'MotorTorqueActual',zeros(4,1));
            trajectory=adaptiveDriverLocalTrajectory(track,11,0,0.25, ...
                10,powertrain,testCase.Config);
            testCase.verifyEqual(trajectory.LeftWidth(1),2.9,AbsTol=1e-12);
            testCase.verifyEqual(trajectory.RightWidth(1),3.1,AbsTol=1e-12);
        end
        function unplannedSpeedUsesGeometryAndAccelerates(testCase)
            track=testCase.makeTrack(0);
            track.ReferenceSpeed(:)=0;
            sensor=testCase.makeSensor(track,0.2);
            command=fsaeAdaptiveAutocrossDriverStep( ...
                track,sensor,testCase.makeState(),testCase.Config);
            testCase.verifyGreaterThan(command.LongitudinalAccelerationRequest,0);
        end
        function invalidPoseResetsPredictionAndRequestsBraking(testCase)
            track=testCase.makeTrack(0);
            sensor=testCase.makeSensor(track,10);
            sensor.PoseValid=false;
            [command,next]=fsaeAdaptiveAutocrossDriverStep( ...
                track,sensor,testCase.makeState(),testCase.Config);
            testCase.verifyEqual(command.LongitudinalAccelerationRequest, ...
                -testCase.Config.MaximumDeceleration);
            testCase.verifyEqual(next.PredictiveControls,zeros(2,16));
            testCase.verifyEqual(next.PreviousSteering,0);
        end
        function standingStartDoesNotWrapIntoFalseFinishStop(testCase)
            track=testCase.makeTrack(0);
            track.IsClosed=true;
            track.ReferenceSpeed(1:10)=0;
            sensor=testCase.makeSensor(track,10);
            sensor.PositionX=75;
            state=testCase.makeState();
            state.PreviousIndex=76;
            state.PreviousReferenceIndex=76;
            command=fsaeAdaptiveAutocrossDriverStep(track,sensor,state,testCase.Config);
            testCase.verifyGreaterThan(command.LongitudinalAccelerationRequest,0);
        end
    end
    methods (Static, Access=private)
        function track=makeTrack(curvature)
            s=(0:79).';
            x=s; y=zeros(80,1);
            if curvature~=0
                x=sin(curvature*s)/curvature;
                y=(1-cos(curvature*s))/curvature;
            end
            track=struct('SampleCount',uint32(80),'SampleDistance',1, ...
                'TrackLength',80,'IsClosed',false,'ReferencePathValid',false, ...
                'ReferenceSampleDistance',1,'X',x,'Y',y, ...
                'Heading',curvature*s,'Curvature',curvature*ones(80,1), ...
                'ReferenceX',x,'ReferenceY',y,'ReferenceHeading',curvature*s, ...
                'ReferenceCurvature',curvature*ones(80,1), ...
                'ReferenceEnvelopeClearance',2*ones(80,1), ...
                'ReferenceBoundaryCorrectionSign',zeros(80,1), ...
                'ReferenceSpeed',15*ones(80,1), ...
                'LeftHalfWidth',3*ones(80,1),'RightHalfWidth',3*ones(80,1));
        end
        function sensor=makeSensor(track,speed)
            sensor=struct('PositionX',track.X(11),'PositionY',track.Y(11), ...
                'Heading',track.Heading(11),'LongitudinalSpeed',speed, ...
                'LateralSpeed',0,'YawRate',speed*track.Curvature(11), ...
                'PoseValid',true,'IMUValid',true,'AccelX',0,'AccelY',0);
        end
        function state=makeState()
            state=struct('PreviousIndex',11,'PreviousReferenceIndex',11, ...
                'PreviousSteering',0,'SpeedIntegrator',0, ...
                'PredictiveControls',zeros(2,16));
        end
    end
end
