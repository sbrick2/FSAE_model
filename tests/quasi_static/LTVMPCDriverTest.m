classdef LTVMPCDriverTest < matlab.unittest.TestCase
    properties (SetAccess=private)
        Config
        Parameters
        Environment
    end
    properties (TestParameter)
        DynamicsModel={"7DOF","10DOF"}
    end
    methods (TestClassSetup)
        function readConfiguration(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
            cleanup=onCleanup(@()close(dictionary));
            section=getSection(dictionary,'Design Data');parameters=struct;
            for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension"]
                parameters.(group)=getValue(getEntry(section,group));
            end
            environment=struct('Gravity',9.80665,'AirDensity',1.225, ...
                'RoadGripScale',ones(4,1),'RoadMuLimit',Inf(4,1),'WindVelocityGlobal',zeros(3,1));
            cfg=createLapSimulationConfig();
            testCase.Config=createLTVMPCDriverConfig(cfg.Driver,parameters,environment,0.5);
            testCase.Parameters=parameters;testCase.Environment=environment;
        end
    end
    methods (Test)
        function speedAndCurvatureChangePrediction(testCase)
            [slow,~]=ltvMPCDiscreteModel(5,0,testCase.Config);
            [fast,~]=ltvMPCDiscreteModel(15,0.05,testCase.Config);
            testCase.verifyGreaterThan(norm(fast-slow,'fro'),0.1);
            testCase.verifyTrue(all(isfinite(fast(:))));
        end
        function steadyCornerSatisfiesIndependentForceBalance(testCase)
            c=testCase.Config;p=c.Prediction;v=8;k=0.04;
            front=p.Mass*v*v*k*p.RearDistance/p.Wheelbase;
            rear=p.Mass*v*v*k*p.FrontDistance/p.Wheelbase;
            beta=p.RearDistance*k-rear/p.RearStiffness;
            delta=front/p.FrontStiffness+beta+p.FrontDistance*k;
            x=[0;-beta;v*beta;v*k;v];
            [A,B]=ltvMPCDiscreteModel(v,k,c);
            testCase.verifyEqual(A*x+B*[delta;0],x,AbsTol=1e-10);
        end
        function standingStartProducesPositiveAcceleration(testCase)
            t=LTVMPCDriverTest.preview(8,0,3);
            [u,info]=ltvMPCControl(zeros(5,1),zeros(2,1),zeros(2,12),t,testCase.Config);
            testCase.verifyFalse(info.FallbackActive);
            testCase.verifyGreaterThan(u(2,1),0.5);
            testCase.verifyEqual(u(1,:),zeros(1,12),AbsTol=1e-6);
        end
        function offsetCorrectionRespectsSteeringAndSlew(testCase)
            c=testCase.Config;t=LTVMPCDriverTest.preview(10,0,3);
            [u,info]=ltvMPCControl([0.3;0;0;0;10],zeros(2,1),zeros(2,12),t,c);
            testCase.verifyFalse(info.FallbackActive);
            testCase.verifyLessThan(u(1,1),0);
            testCase.verifyLessThanOrEqual(max(abs(u(1,:))),c.MaximumSteeringAngle+1e-6);
            testCase.verifyLessThanOrEqual(abs(u(1,1)),c.MaximumSteeringRate*c.Options.OptimizationSampleTime+1e-6);
            testCase.verifyLessThanOrEqual(max(abs(diff(u(1,:)))),c.MaximumSteeringRate*c.Options.HorizonStep+1e-6);
        end
        function previewSlowdownProducesBraking(testCase)
            t=LTVMPCDriverTest.preview(5,0,3);
            [u,~]=ltvMPCControl([0;0;0;0;12],zeros(2,1),zeros(2,12),t,testCase.Config);
            testCase.verifyLessThan(u(2,1),0);
            testCase.verifyGreaterThanOrEqual(min(u(2,:)),-testCase.Config.MaximumDeceleration);
        end
        function impossibleBoundaryActivatesFallback(testCase)
            t=LTVMPCDriverTest.preview(10,0,0.1);
            [u,info]=ltvMPCControl([1;0;0;0;10],zeros(2,1),zeros(2,12),t,testCase.Config);
            testCase.verifyTrue(info.FallbackActive);
            testCase.verifyFalse(info.Feasible);
            testCase.verifyTrue(all(isfinite(u(:))));
        end
        function finalPreviewDoesNotWrapToStandingStart(testCase)
            track=struct('SampleCount',uint32(20),'SampleDistance',1,'TrackLength',20, ...
                'IsClosed',true,'Curvature',zeros(20,1),'ReferenceSpeed',[0;10*ones(19,1)], ...
                'LeftHalfWidth',3*ones(20,1),'RightHalfWidth',3*ones(20,1));
            t=ltvMPCPreview(track,19,10,testCase.Config);
            testCase.verifyEqual(t.Speed,10*ones(12,1),AbsTol=1e-12);
        end
        function invalidTimingFailsBeforeCompilation(testCase)
            cfg=createLapSimulationConfig();cfg.Driver.LTVMPC.OptimizationSampleTime=0.053;
            testCase.verifyError(@()createLTVMPCDriverConfig(cfg.Driver,testCase.Parameters, ...
                testCase.Environment,0.5),'FSAE:LTVMPC:SampleTimes');
        end
        function invalidSensorRequestsHydraulicBraking(testCase)
            [track,sensor,powertrain]=LTVMPCDriverTest.inputs();sensor.PoseValid=false;
            driver=LTVMPCDriver();driver.Config=testCase.Config;
            cleanup=onCleanup(@()release(driver));
            [command,debug]=driver(track,sensor,powertrain,true);
            testCase.verifyEqual(command.MotorTorqueTargets,zeros(4,1));
            testCase.verifyEqual(command.HydraulicBrakeFractionRequest,1);
            testCase.verifyTrue(debug.FallbackActive);
            testCase.verifyFalse(debug.OptimizationUpdated);
        end
        function resetRepeatsTheSameFirstCommand(testCase)
            [track,sensor,powertrain]=LTVMPCDriverTest.inputs();
            driver=LTVMPCDriver();driver.Config=testCase.Config;
            cleanup=onCleanup(@()release(driver));
            [first,debug]=driver(track,sensor,powertrain,true);
            driver(track,sensor,powertrain,false);
            [repeated,~]=driver(track,sensor,powertrain,true);
            testCase.verifyEqual(repeated,first);
            testCase.verifyTrue(debug.OptimizationUpdated);
            testCase.verifyGreaterThan(sum(first.MotorTorqueTargets),0);
        end
        function selectsMatchingPlantWithoutNonlinearPlan(testCase,DynamicsModel)
            cfg=createLapSimulationConfig();cfg.Driver.Model="ltv_mpc";cfg.Vehicle.DynamicsModel=DynamicsModel;
            selection=resolveLapModelSelection(cfg);
            testCase.verifyEqual(selection.TopModel,"FSAE_LTVMPC_"+DynamicsModel);
            testCase.verifyEqual(selection.DriverModel,"LTVMPCPathTrackingDriver");
            testCase.verifyEqual(selection.ControllerModel,"MechanicalControlVehicleController");
        end
        function modelHasResetAndDiagnosticOutputs(testCase)
            load_system('LTVMPCPathTrackingDriver');
            cleanup = onCleanup(@() close_system('LTVMPCPathTrackingDriver', 0));
            core=Simulink.ID.getFullName('LTVMPCPathTrackingDriver:11');
            testCase.verifyEqual(string(get_param(core,'System')),"LTVMPCDriver");
            testCase.verifyEqual(string(get_param(core,'Config')),"LTVDriverConfig");
            testCase.verifyEqual(string(get_param(Simulink.ID.getFullName('LTVMPCPathTrackingDriver:7'), ...
                'SampleTime')),"LTVControlSampleTime");
        end
        function replayNormalizesAccelerationWithLTVLimit(testCase)
            cfg=createLapSimulationConfig();cfg.Driver.Model="ltv_mpc";
            pedals=deriveRaceReplayDriverRequests(struct('AccelerationRequest',4),cfg.Driver);
            testCase.verifyEqual(pedals.Accelerator,50,AbsTol=1e-12);
            testCase.verifyEqual(pedals.Brake,0,AbsTol=1e-12);
            testCase.verifyTrue(pedals.Equivalent);
        end
    end
    methods (Static)
        function [track,sensor,powertrain]=inputs()
            n=40;station=(0:n-1)'*0.5;
            track=struct('SampleCount',uint32(n),'SampleDistance',0.5,'TrackLength',station(end), ...
                'IsClosed',false,'X',station,'Y',zeros(n,1),'Heading',zeros(n,1), ...
                'Curvature',zeros(n,1),'ReferenceSpeed',sqrt(4*station), ...
                'LeftHalfWidth',3*ones(n,1),'RightHalfWidth',3*ones(n,1));
            sensor=struct('PoseValid',true,'IMUValid',true,'PowertrainValid',true, ...
                'PositionX',0,'PositionY',0,'Heading',0,'LongitudinalSpeed',0, ...
                'LateralSpeed',0,'YawRate',0,'SteeringRackAngle',0,'AccelX',0,'AccelY',0,'WheelSpeed',zeros(4,1));
            powertrain=struct('MotorSpeed',zeros(4,1),'BatterySOC',0.5);
        end
        function t=preview(speed,curvature,width)
            t=struct('Speed',speed*ones(12,1),'Curvature',curvature*ones(12,1), ...
                'LeftWidth',width*ones(12,1),'RightWidth',width*ones(12,1), ...
                'Acceleration',zeros(12,1),'Distance',(1:12)'*0.8);
        end
    end
end
