classdef MechanicalActuatorDriverTest < matlab.unittest.TestCase
    % Contracts of direct actuator requests shared by planner and controller.
    properties (SetAccess=private)
        Prediction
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
            testCase.Prediction=createMechanicalDriverPredictionConfig(parameters,environment);
        end
    end
    methods (Test)
        function iterationLimitRetainsUnacceptedInfeasiblePlan(testCase)
            [track,p]=iterationLimitProblem(testCase.Prediction);
            plan=planMechanicalActuatorMinimumTime(track,p,InitialSpeed=10, ...
                StageFunction=@iterationLimitStage,Algorithm="sparse-sqp", ...
                MaximumIterations=1,MaximumRefinements=0);
            testCase.verifyEqual(plan.ExitFlag,0);
            testCase.verifyGreaterThan(plan.ConstraintViolation,1e-3);
            testCase.verifyFalse(plan.Accepted);
            testCase.verifyNumElements(plan.NumericalAttempts,1);
        end
        function iterationLimitContinuesInfeasiblePlanToAcceptance(testCase)
            [track,p]=iterationLimitProblem(testCase.Prediction);
            plan=planMechanicalActuatorMinimumTime(track,p,InitialSpeed=10, ...
                StageFunction=@iterationLimitStage,Algorithm="sparse-sqp", ...
                MaximumIterations=1,MaximumRefinements=6);
            testCase.verifyGreaterThan(plan.NumericalAttempts(1).ConstraintViolation,1e-3);
            testCase.verifyGreaterThan(numel(plan.NumericalAttempts),1);
            testCase.verifyTrue(plan.Accepted);
            testCase.verifyLessThanOrEqual(plan.ConstraintViolation,1e-3);
            testCase.verifyLessThanOrEqual(plan.FirstOrderOptimality,0.05);
        end
        function automaticContinuationRestoresPhysicalDefects(testCase)
            [track,p]=iterationLimitProblem(testCase.Prediction,75);
            seed=planMechanicalActuatorMinimumTime(track,p,NodeDistance=1,InitialSpeed=10, ...
                StageFunction=@iterationLimitStage,Algorithm="sparse-sqp", ...
                MaximumIterations=1,MaximumRefinements=0);
            plan=planMechanicalActuatorMinimumTime(track,p,NodeDistance=1,InitialSpeed=10, ...
                StageFunction=@iterationLimitStage,InitialPlan=seed, ...
                MaximumIterations=5,MaximumRefinements=0);
            testCase.verifyFalse(seed.Feasible);
            testCase.verifyTrue(isfield(plan.SolverOutput,'Restoration'));
            testCase.verifyTrue(plan.Accepted);
            testCase.verifyEqual(plan.IntegrationSubsteps,seed.IntegrationSubsteps);
        end
        function lowSpeedShootingHasBoundedSensitivity(testCase)
            fixture=load(fullfile(fileparts(mfilename('fullpath')), ...
                'fixtures','MechanicalMinimumTimeLowSpeed.mat'));
            p=fixture.p;z=fixture.z;
            limit=mechanicalDriverPlanningIntegrationStep([z(1:22),z(23:44)],p);
            steps=ceil(z(51)/limit)+1;
            perturbation=1e-6*max(p.StateScale(7),abs(z(7)));
            plus=z;minus=z;
            plus(7)=plus(7)+perturbation;minus(7)=minus(7)-perturbation;
            [~,positive]=mechanicalDriverActuatorStage(plus,fixture.k,fixture.h, ...
                [1.5,1.5],[1.5,1.5],p,steps,false);
            [~,negative]=mechanicalDriverActuatorStage(minus,fixture.k,fixture.h, ...
                [1.5,1.5],[1.5,1.5],p,steps,false);
            sensitivity=(positive-negative)/(2*perturbation);
            testCase.verifyLessThanOrEqual(z(51)/steps,p.WheelIntegrationStep);
            testCase.verifyLessThan(norm(sensitivity,Inf),10);
        end
        function rearStabilityUsesPhysicalTireBranchAndContact(testCase)
            p=testCase.Prediction;
            contact=struct('SlipAngle',[0;0;.05;.05],'Camber',zeros(4,1),'NormalLoad',800*ones(4,1));
            testCase.verifyFalse(mechanicalDriverUnstableRearContact(contact,p));
            contact.SlipAngle(3:4)=.4;
            testCase.verifyTrue(mechanicalDriverUnstableRearContact(contact,p));
            contact.NormalLoad(3:4)=0;
            testCase.verifyFalse(mechanicalDriverUnstableRearContact(contact,p));
        end
        function commonAbsUsesLoadedWheelFeedback(testCase)
            p=testCase.Prediction;ground=10*ones(4,1);
            omega=ground/p.TireRadius;omega(1)=8/p.TireRadius;
            originalBrake=0.5*p.BrakeMaxTorque;
            [~,brake,~,active]=mechanicalDriverSlipProtection(zeros(4,1),originalBrake, ...
                omega,ground,800*ones(4,1),true(4,1),p,true);
            testCase.verifyTrue(active);
            testCase.verifyGreaterThan(brake,zeros(4,1));
            testCase.verifyLessThan(brake,originalBrake);
            testCase.verifyEqual(brake./originalBrake, ...
                repmat(brake(1)/originalBrake(1),4,1),AbsTol=1e-12);
            [~,unloaded,~,active]=mechanicalDriverSlipProtection(zeros(4,1),originalBrake, ...
                omega,ground,[0;800;800;800],true(4,1),p,true);
            testCase.verifyFalse(active);testCase.verifyEqual(unloaded,originalBrake);
        end
        function transientDriveSlipReducesAppliedMotorTorque(testCase)
            p=testCase.Prediction;
            state=zeros(26,1);state(5)=10;state(17)=0.5;
            state(13:16)=5;state(19:22)=5;state(23:26)=12.5/p.TireRadius;
            [~,d]=mechanicalDriverActuatorDynamics(state,[0;5*ones(4,1);0],0,0,p,0.01);
            testCase.verifyLessThan(d.Allocation.MotorTorque,5*ones(4,1));
            testCase.verifyGreaterThan(d.Allocation.MotorTorque,zeros(4,1));
            testCase.verifyEqual(d.Allocation.BrakeTorque,zeros(4,1));
        end
        function wheelFeedbackProducesForceBeforeCoastingTorque(testCase)
            p=testCase.Prediction;
            state=zeros(26,1);state(5)=10;state(17)=0.5;
            state(23:26)=1.1*state(5)/p.TireRadius;
            [dx,d]=mechanicalDriverActuatorDynamics(state,zeros(6,1),0,0,p,0.01);
            testCase.verifyGreaterThan(sum(d.ForceX),500);
            testCase.verifyLessThan(dx(23:26),zeros(4,1));
            testCase.verifyEqual(dx(23:26),-d.ForceX*p.TireRadius/p.WheelInertia,AbsTol=1e-10);
        end
        function launchTorqueFirstAcceleratesPhysicalWheels(testCase)
            p=testCase.Prediction;
            state=zeros(26,1);state(5)=10;state(17)=0.5;
            state(23:26)=state(5)/p.TireRadius;
            coast=state;state(13:16)=5;state(19:22)=5;
            [~,coastDiagnostic]=mechanicalDriverActuatorDynamics(coast,zeros(6,1),0,0,p,0.01);
            [dx,driveDiagnostic]=mechanicalDriverActuatorDynamics(state,[0;5*ones(4,1);0],0,0,p,0.01);
            testCase.verifyEqual(driveDiagnostic.ForceX,coastDiagnostic.ForceX,AbsTol=1e-10);
            testCase.verifyGreaterThan(dx(23:26),zeros(4,1));
            next=mechanicalDriverActuatorPrediction(state,[0;5*ones(4,1);0],0,0,0.08,p);
            testCase.verifyGreaterThan(next(5),state(5));
            testCase.verifyTrue(all(isfinite(next)));
        end
        function sensorMeanDoesNotApplyAckermannTwice(testCase)
            p=testCase.Prediction;
            for rack=[-0.5,-0.2,0,0.2,0.5]
                query=rack;
                if p.SteeringTable(1,5)>0.5
                    query=min(p.SteeringTable(end,1),max(p.SteeringTable(1,1),query));
                end
                wheels=fsaeWheelSteerAngles(query,p.Wheelbase,p.TrackFront,p.AckermannRate,p.SteeringTable);
                reconstructed=mechanicalDriverRackFromMeanSteer(mean(wheels(1:2)),p);
                testCase.verifyEqual(reconstructed,query,AbsTol=1e-7);
            end
        end
        function independentMotorTargetsAndFixedBrakeCircuit(testCase)
            p=testCase.Prediction;targets=[2;4;6;8];
            a=mechanicalDriverActuatorCommand([0;targets;0.25],1e6*ones(4,1), ...
                10*ones(4,1),targets,0.5,0.01,p);
            testCase.verifyEqual(a.MotorTorque,targets,AbsTol=1e-12);
            testCase.verifyEqual(a.BrakeTorque./p.BrakeMaxTorque,0.25*ones(4,1),AbsTol=1e-12);
        end
        function fullBatteryStillAllowsHydraulicBraking(testCase)
            p=testCase.Prediction;
            a=mechanicalDriverActuatorCommand([0;-5*ones(4,1);0.5],1e6*ones(4,1), ...
                100*ones(4,1),-5*ones(4,1),1,0.01,p);
            testCase.verifyEqual(a.MotorTorque,zeros(4,1));
            testCase.verifyEqual(a.BrakeTorque,0.5*p.BrakeMaxTorque,AbsTol=1e-12);
        end
        function separateDriveAndRegenerationPowerCaps(testCase)
            p=testCase.Prediction;p.DrivePowerLimit=200;p.RegenPowerLimit=100;
            targets=[10;-10;10;-10];speed=100*ones(4,1);
            a=mechanicalDriverActuatorCommand([0;targets;0],1e6*ones(4,1), ...
                speed,targets,0.5,0.01,p);
            testCase.verifyLessThanOrEqual(sum(max(a.MotorTorque.*speed,0))/p.InverterEfficiency,200+1e-8);
            testCase.verifyLessThanOrEqual(-sum(min(a.MotorTorque.*speed,0))*p.InverterEfficiency,100+1e-8);
            testCase.verifyGreaterThan(sum(abs(a.MotorTorque)),0);
        end
        function torqueSlewAndOverspeedActOnActualCommands(testCase)
            p=testCase.Prediction;p.TorqueRate=100;
            request=[0;2*p.MotorTorqueLimit*ones(4,1);0];
            a=mechanicalDriverActuatorCommand(request,1e6*ones(4,1), ...
                [p.MotorSpeedLimit;100;100;100],zeros(4,1),0.5,0.01,p);
            testCase.verifyEqual(a.MotorTorque(1),0);
            testCase.verifyEqual(a.MotorTorque(2:4),ones(3,1),AbsTol=1e-12);
        end
        function actuatorShootingAgreesWithCompiledFlow(testCase)
            p=testCase.Prediction;
            p.ControlScale=[0.5;p.MotorTorqueLimit*ones(4,1);1];p.StateScale(17)=0.01;
            state=zeros(22,1);state(5)=10;state(17)=0.5;
            state(13:16)=[4;5;6;7];state(19:22)=state(13:16);
            control=[0.03;4;5;6;7;0.1];dt=0.045;
            next=mechanicalDriverActuatorPrediction(state,control,0,0,dt,p,3);
            z=[state;next;control;dt];inputs={z,[0,0],[0,0],[2,2],[2,2],p,3,false};
            [compiled,~]=ensureMechanicalDriverActuatorStage(p);
            [c,eq]=mechanicalDriverActuatorStage(inputs{:});
            [compiledC,compiledEq]=compiled(inputs{:});
            testCase.verifyEqual(eq,zeros(22,1),AbsTol=1e-10);
            testCase.verifyEqual(compiledC,c,AbsTol=1e-6);
            testCase.verifyEqual(compiledEq,eq,AbsTol=1e-6);
        end
    end
end

function [track,p]=iterationLimitProblem(p,length)
if nargin<2,length=2;end
p.ControlScale=[0.5;p.MotorTorqueLimit*ones(4,1);1];
p.IntegrationStep=1;
track=struct('X',0:length,'Y',zeros(1,length+1),'SampleDistance',1, ...
    'Length',length,'IsClosed',false,'Curvature',zeros(1,length+1), ...
    'Heading',zeros(1,length+1),'LeftHalfWidth',2*ones(1,length+1), ...
    'RightHalfWidth',2*ones(1,length+1),'ReferenceSpeed',10*ones(1,length+1));
end

function [c,eq,jc,je]=iterationLimitStage(z,~,~,~,~,~,~,~)
% A nonlinear interval defect remains infeasible after one SQP step.
c=-ones(28,1);eq=zeros(22,1);eq(1)=z(51)^2-0.21^2;
jc=zeros(28,51);je=zeros(22,51);je(1,51)=2*z(51);
end
