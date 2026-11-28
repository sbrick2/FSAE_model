classdef MechanicalDriverGeometryTest < matlab.unittest.TestCase
    % Sensor, state and effective-limit contracts after geometry import.
    properties (SetAccess=private)
        Parameters
        Environment
        Driver
        Prediction
    end
    properties (TestParameter)
        Limit = struct('calibration',0.5,'smallerUserLimit',0.2)
    end
    methods (TestClassSetup)
        function readPhysicalData(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
            cleanup=onCleanup(@()close(dictionary));
            section=getSection(dictionary,'Design Data');parameters=struct();
            for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension"]
                parameters.(group)=getValue(getEntry(section,group));
            end
            environment=struct('Gravity',9.80665,'AirDensity',1.225, ...
                'RoadGripScale',ones(4,1),'RoadMuLimit',Inf(4,1), ...
                'WindVelocityGlobal',zeros(3,1));
            cfg=createLapSimulationConfig();
            testCase.Parameters=parameters;testCase.Environment=environment;
            testCase.Driver=cfg.Driver;
            testCase.Prediction=configureMechanicalActuatorPrediction(parameters,environment,cfg.Driver);
        end
    end
    methods (Test)
        function warmStartInvertsFrontMeanAfterRemovingToe(testCase)
            [track,p,result,rack]=geometryLap(testCase.Prediction);
            seed=createMechanicalDriverWarmStart(track,p,result,NodeDistance=1);
            testCase.verifyEqual(seed.State(18,:),rack*ones(size(seed.Station)),AbsTol=1e-7);
            testCase.verifyFalse(seed.Accepted);
        end
        function warmStartUsesAppliedTorqueForBothMotorStates(testCase)
            [track,p,result]=geometryLap(testCase.Prediction);
            seed=createMechanicalDriverWarmStart(track,p,result,NodeDistance=1);
            testCase.verifyEqual(seed.State(19:22,:),seed.State(13:16,:));
            testCase.verifyEqual(seed.State(19:22,2),[2;3;4;5]);
            testCase.verifyEqual(seed.Control(2:5,1),[5;6;7;8]);
        end
        function warmStartPreservesMeasuredBatteryHistory(testCase)
            [track,p,result]=geometryLap(testCase.Prediction);
            seed=createMechanicalDriverWarmStart(track,p,result,NodeDistance=1);
            testCase.verifyEqual(seed.State(17,:),0.7-0.01*seed.Station,AbsTol=1e-12);
        end
        function actuatorConfigReportsEffectiveLimit(testCase,Limit)
            [parameters,driver,plan,expected]=limitedConfiguration(testCase,Limit);
            config=createMechanicalActuatorDriverConfig(driver,parameters, ...
                testCase.Environment,0.1,plan,RequireAccepted=false);
            testCase.verifyEqual(config.MaximumSteeringAngle,expected,AbsTol=1e-12);
            testCase.verifyEqual(config.MaximumSteeringAngle,config.Prediction.MaximumSteeringAngle);
        end
        function forceConfigReportsEffectiveLimit(testCase,Limit)
            [parameters,driver,plan,expected]=limitedConfiguration(testCase,Limit);
            config=createMechanicalDriverConfig(driver,parameters, ...
                testCase.Environment,0.1,plan,RequireAccepted=false);
            testCase.verifyEqual(config.MaximumSteeringAngle,expected,AbsTol=1e-12);
            testCase.verifyEqual(config.MaximumSteeringAngle,config.Prediction.MaximumSteeringAngle);
        end
        function coldSeedAccumulatesPhysicalBatteryUse(testCase)
            track=shortStraight();p=testCase.Prediction;
            plan=planMechanicalActuatorMinimumTime(track,p,InitialSpeed=5, ...
                MaximumIterations=1,MaximumSolveSeconds=1e-6,MaximumRefinements=0);
            defects=batteryDefects(track,p,plan);
            testCase.verifyLessThan(plan.State(17,end),p.InitialSOC);
            testCase.verifyEqual(defects,zeros(size(defects)),AbsTol=1e-9);
            testCase.verifyFalse(plan.Accepted);
        end
        function replayCapturesGeometryAndEffectiveLimit(testCase,Limit)
            [parameters,driver,~,expected]=limitedConfiguration(testCase,Limit);
            cfg=struct('Driver',driver);
            snapshot=createRaceReplaySnapshot(struct(),parameters,cfg, ...
                TireMetadata=struct('Model',"fixture"));
            testCase.verifyEqual(snapshot.Driver.MaximumSteeringAngle,expected,AbsTol=1e-12);
            testCase.verifyEqual(snapshot.Geometry.SteeringTable, ...
                suspensionAckermannParameters(parameters.Vehicle));
            testCase.verifyEqual(snapshot.Geometry.SuspensionKinematicsTable, ...
                suspensionKinematicsParameters(parameters.Vehicle));
        end
    end
end

function track=shortStraight()
track=struct('X',(0:0.1:0.2)','Y',zeros(3,1),'Heading',zeros(3,1), ...
    'Curvature',zeros(3,1),'SampleDistance',0.1,'Length',0.2, ...
    'IsClosed',false,'ReferenceSpeed',5*ones(3,1), ...
    'LeftHalfWidth',2*ones(3,1),'RightHalfWidth',2*ones(3,1));
end

function defects=batteryDefects(track,p,plan)
defects=zeros(1,numel(plan.Interval));
for j=1:numel(plan.Interval)
    z=[plan.State(:,j);plan.State(:,j+1);plan.Control(:,j);plan.Interval(j)];
    [~,eq]=mechanicalDriverActuatorStage(z,[0,0],[0,0], ...
        [track.LeftHalfWidth(1),track.LeftHalfWidth(1)], ...
        [track.RightHalfWidth(1),track.RightHalfWidth(1)], ...
        p,plan.IntegrationSubsteps(j),false);
    defects(j)=eq(17);
end
end

function [track,p,result,rack]=geometryLap(p)
% An asymmetric calibrated mapping and nonzero toe expose mean-angle aliasing.
p.SteeringTable=[-0.5,-0.35,-0.70,0.04,1;0,0,0,0,1;0.5,0.70,0.35,-0.04,1];
p.KinematicsTable(:,6)=0.035;p.KinematicsTable(:,7)=-0.005;
p.KinematicsTable(:,10)=1;
rack=0.42;body=[-0.004;0.013;-0.005];
[~,toe]=fsaeSuspensionKinematics(-p.BodyCornerMap*body,body(2),body(3),p.KinematicsTable);
wheel=fsaeWheelSteerAngles(rack,p.Wheelbase,p.TrackFront,p.AckermannRate,p.SteeringTable)+toe;
time=(0:2)';zero=zeros(3,1);
track=struct('X',time,'Y',zero,'Heading',zero,'Curvature',zero, ...
    'SampleDistance',1,'Length',2,'IsClosed',false,'ReferenceSpeed',ones(3,1));
result=struct('Meta',struct('Valid',true,'Completed',true),'Time',time, ...
    'Track',struct('EventDistance',time),'Metrics',struct('LapTime',2));
result.Vehicle=struct('X',time,'Y',zero,'Psi',zero,'Ux',ones(3,1), ...
    'Uy',zero,'YawRate',zero,'VerticalPosition',body(1)*ones(3,1), ...
    'RollAngle',body(2)*ones(3,1),'PitchAngle',body(3)*ones(3,1));
result.Sensor=struct('SteeringRackAngle',mean(wheel(1:2))*ones(3,1));
result.Powertrain=struct('MotorTorqueActual',repmat([2,3,4,5],3,1));
result.Battery=struct('SOC',[0.7;0.69;0.68]);
result.Driver=struct('SteeringRackAngleRequest',rack*ones(3,1));
result.Actuator=struct('MotorTorqueRequest',repmat([5,6,7,8],3,1), ...
    'FrictionBrakeTorqueRequest',zeros(3,4));
end

function [parameters,driver,plan,expected]=limitedConfiguration(testCase,limit)
parameters=testCase.Parameters;driver=testCase.Driver;
% Keep this limit regression independent of whether a checkout has a curve.
parameters.Vehicle.SuspensionKinematics.Enabled=false;
driver.MaximumSteeringAngle=limit;
prediction=configureMechanicalActuatorPrediction(parameters,testCase.Environment,driver);
testCase.assertEqual(prediction.MaximumSteeringAngle,limit);
parameters.Vehicle=testCase.Parameters.Vehicle;
table=suspensionAckermannParameters(parameters.Vehicle);
expected=limit;
if table(1,5)>0.5
    expected=min(limit,min(-table(1,1),table(end,1)));
end
plan=struct('Accepted',false,'Station',[0;1;2],'State',zeros(22,3),'Control',zeros(6,2));
end
