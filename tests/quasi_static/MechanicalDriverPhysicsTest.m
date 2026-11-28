classdef MechanicalDriverPhysicsTest < matlab.unittest.TestCase
    % Physical contracts of the reduced driver and the actuator interface.
    properties (SetAccess=private)
        Prediction
        State
    end
    methods (TestClassSetup)
        function loadCurrentPlantData(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
            cleanup=onCleanup(@() close(dictionary));
            section=getSection(dictionary,'Design Data');
            groups={'Vehicle','Tire','Aero','Powertrain','Battery','Brake','Vehicle10DOFSuspension'};
            parameters=struct();
            for group=groups
                parameters.(group{1})=getValue(getEntry(section,group{1}));
            end
            environment=struct('Gravity',9.80665,'AirDensity',1.225, ...
                'RoadGripScale',ones(4,1),'RoadMuLimit',inf(4,1), ...
                'WindVelocityGlobal',zeros(3,1));
            testCase.Prediction=createMechanicalDriverPredictionConfig(parameters,environment);
            state=zeros(22,1); state(5)=10; state(17)=1;
            testCase.State=state;
        end
    end
    methods (Test)
        function driveRequestDoesNotBecomeInstantAcceleration(testCase)
            [~,coast]=mechanicalDriverDynamics(testCase.State,[0;0;0],0,0,testCase.Prediction,0.005);
            [dx,drive]=mechanicalDriverDynamics(testCase.State,[0;2000;0],0,0,testCase.Prediction,0.005);
            testCase.verifyEqual(drive.AccelX,coast.AccelX,AbsTol=1e-8);
            testCase.verifyGreaterThan(sum(drive.Allocation.MotorTorque),0);
            testCase.verifyGreaterThan(sum(dx(13:16)),0);
        end
        function lateralSlipConsumesLongitudinalCapacity(testCase)
            p=testCase.Prediction; fz=800*ones(4,1);
            straight=mechanicalDriverTireCapacity(zeros(4,1),zeros(4,1),fz,p);
            corner=mechanicalDriverTireCapacity(0.2*ones(4,1),zeros(4,1),fz,p);
            testCase.verifyLessThan(corner,straight);
        end
        function torqueRampHasNoAdditionalMotorFilter(testCase)
            p=testCase.Prediction;p.TorqueRate=100;
            state=testCase.State;h=0.01;u=[0;10000;0];
            [~,d]=mechanicalDriverDynamics(state,u,0,0,p,h,true);
            next=mechanicalDriverPrediction(state,u,0,0,h,p,1);
            testCase.verifyGreaterThan(sum(d.Allocation.MotorTorque),0);
            testCase.verifyLessThanOrEqual(abs(next(13:16)-state(13:16)),h*p.TorqueRate+1e-8);
            testCase.verifyEqual(next(13:16),d.Allocation.MotorTorque,AbsTol=1e-10);
            testCase.verifyEqual(next(19:22),next(13:16),AbsTol=1e-10);
            testCase.verifyGreaterThan(next(5),state(5));
        end
        function driveSlipReducesLateralForce(testCase)
            p=testCase.Prediction; fz=800*ones(4,1); alpha=0.1*ones(4,1);
            capacity=mechanicalDriverTireCapacity(alpha,zeros(4,1),fz,p);
            [~,pure]=mechanicalDriverWheelForces(zeros(4,1),alpha,zeros(4,1),fz,p);
            [~,combined]=mechanicalDriverWheelForces(0.8*capacity,alpha,zeros(4,1),fz,p);
            testCase.verifyLessThan(abs(combined),abs(pure));
        end
        function liftedWheelHasNoManufacturedForce(testCase)
            p=testCase.Prediction;
            [fx,fy,capacity]=mechanicalDriverWheelForces(500*ones(4,1), ...
                0.1*ones(4,1),zeros(4,1),[0;800;800;800],p);
            testCase.verifyEqual([fx(1),fy(1),capacity(1)],zeros(1,3));
        end
        function accelerationTransfersLoadToRear(testCase)
            p=testCase.Prediction;
            [~,before]=mechanicalDriverDynamics(testCase.State,[0;1800;0],0,0,p,0.005);
            [next,after]=mechanicalDriverPrediction(testCase.State,[0;1800;0],0,0,0.5,p);
            frontBefore=sum(before.NormalLoad(1:2))/sum(before.NormalLoad);
            frontAfter=sum(after.NormalLoad(1:2))/sum(after.NormalLoad);
            testCase.verifyLessThan(frontAfter,frontBefore);
            testCase.verifyGreaterThan(next(5),testCase.State(5));
            testCase.verifyTrue(all(isfinite(next)));
        end
        function fixedHydraulicProportionsRemainFixed(testCase)
            p=testCase.Prediction;
            a=mechanicalDriverAllocate([-1000;0],1200*ones(4,1), ...
                100*ones(4,1),zeros(4,1),1,0.05,p);
            normalized=a.BrakeTorque./p.BrakeMaxTorque;
            testCase.verifyGreaterThan(sum(a.BrakeTorque),0);
            testCase.verifyEqual(normalized,repmat(normalized(1),4,1),AbsTol=1e-12);
            testCase.verifyEqual(a.RegenTorque,zeros(4,1));
            testCase.verifyFalse(a.RegenActive);
        end
        function regenerativeBrakingRequiresSocPermission(testCase)
            p=testCase.Prediction;
            a=mechanicalDriverAllocate([-1000;0],1200*ones(4,1), ...
                100*ones(4,1),zeros(4,1),0.5,0.05,p);
            testCase.verifyTrue(a.RegenActive);
            testCase.verifyGreaterThan(sum(a.RegenTorque),0);
            testCase.verifyLessThan(a.Power,0);
        end
        function commonBrakesCanUseIndependentMotorCompensation(testCase)
            p=testCase.Prediction;
            a=mechanicalDriverAllocate([-1000;0],[0;1200;1200;1200], ...
                100*ones(4,1),zeros(4,1),1,0.05,p);
            testCase.verifyGreaterThan(sum(a.BrakeTorque),0);
            testCase.verifyGreaterThan(a.MotorTorque(1),0);
            testCase.verifyEqual(a.WheelForce(1),0,AbsTol=1e-5);
            testCase.verifyLessThan(abs(a.ForceResidual),2);
            testCase.verifyLessThan(a.ConstraintViolation,1e-7);
        end
        function actualMotorRequestsRespectDrivePower(testCase)
            p=testCase.Prediction; p.DrivePowerLimit=1000;
            speed=0.5*p.MotorSpeedLimit*ones(4,1);
            a=mechanicalDriverAllocate([10000;0],1e5*ones(4,1), ...
                speed,zeros(4,1),1,0.05,p);
            testCase.verifyLessThanOrEqual(a.Power,1000+1e-8);
            testCase.verifyTrue(a.PowerActive);
        end
        function smallForceChangeDoesNotSwitchOffAllMotors(testCase)
            % Recorded full-lap point where the former 60-iteration QP
            % returned zero torque for only the central force request.
            p=testCase.Prediction;
            capacity=[991.373210316501;985.149887480012;3145.85698407336;3140.66193572221];
            speed=[948.442902570477;948.254017638726;948.439752829355;948.257164057248];
            previous=[15.891579776483;15.7903575892715;17.9983338691502;17.723747326409];
            request=[4169.43424395006;-13.6127576332416];
            center=mechanicalDriverAllocate(request,capacity,speed,previous, ...
                0.998781302244035,0.311710970575763,p);
            above=mechanicalDriverAllocate(request+[0.01;0],capacity,speed,previous, ...
                0.998781302244035,0.311710970575763,p);
            below=mechanicalDriverAllocate(request-[0.01;0],capacity,speed,previous, ...
                0.998781302244035,0.311710970575763,p);
            testCase.verifyGreaterThan(sum(center.MotorTorque),50);
            testCase.verifyLessThan(center.ConstraintViolation,1e-8);
            testCase.verifyLessThan(norm(center.MotorTorque-above.MotorTorque,inf),0.01);
            testCase.verifyLessThan(norm(center.MotorTorque-below.MotorTorque,inf),0.01);
        end
        function compiledUnloadedWheelFlowMatchesMatlab(testCase)
            % Full-lap interval where two opposite zero-capacity inequalities
            % made the generated active-set allocator cycle and zero torque.
            fixture=load(fullfile(fileparts(mfilename('fullpath')), ...
                'fixtures','mechanical_driver_unloaded_interval.mat'));
            % The historical fixture predates linkage calibration. A disabled
            % table preserves its original scalar Ackermann-rate geometry.
            fixture.Prediction.SteeringTable=suspensionAckermannParameters(struct());
            [stage,~]=ensureMechanicalDriverStage(fixture.Prediction);
            for fraction=[0,1e-5,1e-4,1e-3]
                z=fixture.LocalState+fraction*fixture.Direction;
                inputs={z,fixture.Curvature,fixture.Heading,fixture.Left, ...
                    fixture.Right,fixture.Prediction,fixture.Substeps,false};
                [c,eq]=mechanicalDriverCollocationStage(inputs{:});
                [compiledC,compiledEq]=stage(inputs{:});
                testCase.verifyEqual(compiledC,c,AbsTol=1e-6);
                testCase.verifyEqual(compiledEq,eq,AbsTol=1e-6);
                testCase.verifyLessThan(max(compiledC),1e-3);
            end
        end
        function misalignedHeadingReducesTrackProgress(testCase)
            state=testCase.State; state(2)=0.3;
            [dx,~]=mechanicalDriverDynamics(state,[0;0;0],0,0,testCase.Prediction,0.005);
            testCase.verifyLessThan(dx(6),state(5));
            testCase.verifyGreaterThan(dx(1),0);
        end
        function smallNormalLoadsKeepContinuousTireForces(testCase)
            p=testCase.Prediction;
            capacity=mechanicalDriverTireCapacity(zeros(4,1),zeros(4,1),[25;49;51;100],p);
            testCase.verifyGreaterThan(capacity,zeros(4,1));
            testCase.verifyGreaterThan(capacity(2)/capacity(3),0.9);
        end
        function suspensionFlowIsContinuousAtZeroCornerVelocity(testCase)
            p=testCase.Prediction;
            positive=zeros(6,1);positive(6)=1e-8;
            negative=zeros(6,1);negative(6)=-1e-8;
            dp=vehicle10DOFSuspensionDynamics(positive,4,3,50,50,zeros(4,1),zeros(4,1), ...
                p.SuspensionMechanics,p.DamperMap);
            dn=vehicle10DOFSuspensionDynamics(negative,4,3,50,50,zeros(4,1),zeros(4,1), ...
                p.SuspensionMechanics,p.DamperMap);
            a=mechanicalDriverBodyStep(positive,dp,0.015,p);
            b=mechanicalDriverBodyStep(negative,dn,0.015,p);
            testCase.verifyEqual(a,b,AbsTol=1e-5);
        end
        function energyInterpolationDoesNotCreateALaunchBarrier(testCase)
            t=struct('Spacing',1,'Curvature',zeros(128,1),'Heading',zeros(128,1), ...
                'Offset',zeros(128,1),'HeadingOffset',zeros(128,1),'Speed',10*ones(128,1), ...
                'LeftWidth',2*ones(128,1),'RightWidth',2*ones(128,1),'Control',zeros(3,128));
            t.Speed(1)=0;
            node=mechanicalDriverSampleTrajectory(t,0.25);
            testCase.verifyEqual(node.Speed,5,AbsTol=1e-12);
            testCase.verifyEqual(node.SpeedSlope,10,AbsTol=1e-12);
        end
        function shootingTimeJacobianMatchesTheNonlinearFlow(testCase)
            p=testCase.Prediction;state=testCase.State;state(5)=1;
            u=[0.05;2000;0];dt=0.16;
            next=mechanicalDriverPrediction(state,u,0,0,dt,p);
            z=[state;next;u;dt];plus=z;minus=z;
            plus(48)=plus(48)+1e-6;minus(48)=minus(48)-1e-6;
            [~,~,~,jacobian]=mechanicalDriverCollocationStage(z,[0,0],[0,0],[2,2],[2,2],p);
            [~,ep]=mechanicalDriverCollocationStage(plus,[0,0],[0,0],[2,2],[2,2],p);
            [~,em]=mechanicalDriverCollocationStage(minus,[0,0],[0,0],[2,2],[2,2],p);
            testCase.verifyEqual(jacobian(:,48),(ep-em)/2e-6,AbsTol=1e-3);
        end
        function fixedShootingMeshAvoidsTimeStepJumps(testCase)
            p=testCase.Prediction;state=testCase.State;state(5)=1;
            u=[0.05;2000;0];dt=0.15;steps=10;
            next=mechanicalDriverPrediction(state,u,0,0,dt,p,steps);
            z=[state;next;u;dt];plus=z;minus=z;
            plus(48)=plus(48)+1e-6;minus(48)=minus(48)-1e-6;
            [~,~,~,jacobian]=mechanicalDriverCollocationStage(z,[0,0],[0,0],[2,2],[2,2],p,steps);
            [~,ep]=mechanicalDriverCollocationStage(plus,[0,0],[0,0],[2,2],[2,2],p,steps);
            [~,em]=mechanicalDriverCollocationStage(minus,[0,0],[0,0],[2,2],[2,2],p,steps);
            testCase.verifyEqual(jacobian(:,48),(ep-em)/2e-6,AbsTol=1e-3);
        end
        function importedCurvatureDoesNotChangePhysicalYaw(testCase)
            p=testCase.Prediction;state=testCase.State;state(4)=0.2;
            t=struct('Spacing',0.25,'Curvature',0.2*ones(128,1), ...
                'Heading',0.1*(0:127).'*0.25,'Offset',zeros(128,1), ...
                'HeadingOffset',zeros(128,1),'Speed',10*ones(128,1), ...
                'LeftWidth',2*ones(128,1),'RightWidth',2*ones(128,1),'Control',zeros(3,128));
            u=[0.05;2000;0];
            straight=mechanicalDriverPrediction(state,u,0,0,0.1,p);
            curved=mechanicalDriverPredictionOnTrack(state,u,t,0.1,p);
            future=mechanicalDriverSampleTrajectory(t,curved(6));
            testCase.verifyEqual(curved(2)+future.Heading,straight(2),AbsTol=1e-10);
        end
        function shootingUsesTheImportedHeadingChange(testCase)
            p=testCase.Prediction;state=testCase.State;u=[0.05;2000;0];dt=0.1;
            next=mechanicalDriverPrediction(state,u,0,0,dt,p);
            [~,eq]=mechanicalDriverCollocationStage([state;next;u;dt], ...
                [0.2,0.2],[0,0],[2,2],[2,2],p);
            testCase.verifyEqual(eq,zeros(22,1),AbsTol=1e-10);
        end
        function residualOnlyEvaluationPreservesThePhysicalConstraints(testCase)
            p=testCase.Prediction;state=testCase.State;u=[0.05;2000;0];dt=0.03;
            next=mechanicalDriverPrediction(state,u,0,0,dt,p,2);
            z=[state;next;u;dt];
            [c,eq]=mechanicalDriverCollocationStage(z,[0,0],[0,0],[2,2],[2,2],p,2,true);
            [value,defect,jc,je]=mechanicalDriverCollocationStage(z,[0,0],[0,0],[2,2],[2,2],p,2,false);
            testCase.verifyEqual(value,c);
            testCase.verifyEqual(defect,eq);
            testCase.verifyEqual(jc,zeros(28,48));
            testCase.verifyEqual(je,zeros(22,48));
        end
    end
end
