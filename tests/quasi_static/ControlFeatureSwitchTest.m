classdef ControlFeatureSwitchTest < matlab.unittest.TestCase
    % Control requests, prediction and actuator behavior share switch state.
    properties (SetAccess=private)
        Parameters
        Environment
        Prediction
    end
    properties (TestParameter)
        Enabled={false,true}
        DynamicsModel={"7DOF","10DOF"}
    end
    methods (TestClassSetup)
        function readPhysicalData(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts'),IncludingSubfolders=true));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'suspension_geometry')));
            dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
            cleanup=onCleanup(@()close(dictionary));
            section=getSection(dictionary,'Design Data');parameters=struct;
            for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake","Vehicle10DOFSuspension"]
                parameters.(group)=getValue(getEntry(section,group));
            end
            environment=struct('Gravity',9.80665,'AirDensity',1.225, ...
                'RoadGripScale',ones(4,1),'RoadMuLimit',Inf(4,1),'WindVelocityGlobal',zeros(3,1));
            testCase.Parameters=parameters;testCase.Environment=environment;
            testCase.Prediction=createMechanicalDriverPredictionConfig(parameters,environment);
        end
    end
    methods (Test)
        function regenerationSwitchReplacesMotorBrakingWithHydraulics(testCase,Enabled)
            p=testCase.Prediction;p.EnableRegen=Enabled;
            [motor,fraction]=mechanicalDriverBrakeBlend(-1000,100*ones(4,1),0.5,p);
            actual=-sum(motor)*p.GearProduct/p.TireRadius+fraction*sum(p.BrakeMaxTorque)/p.TireRadius;
            testCase.verifyEqual(actual,1000,AbsTol=1e-8);
            testCase.verifyEqual(any(motor<0),Enabled);
            testCase.verifyLessThanOrEqual(-sum(motor)*100*p.InverterEfficiency,p.RegenPowerLimit+1e-8);
        end
        function fullBatteryBlocksRegenerationButKeepsBraking(testCase)
            p=testCase.Prediction;p.EnableRegen=true;
            [motor,fraction]=mechanicalDriverBrakeBlend(-1000,100*ones(4,1),1,p);
            testCase.verifyEqual(motor,zeros(4,1));
            testCase.verifyEqual(fraction*sum(p.BrakeMaxTorque)/p.TireRadius,1000,AbsTol=1e-8);
        end
        function disabledRegenerationBlocksDirectMotorTargets(testCase)
            p=testCase.Prediction;p.EnableRegen=false;
            a=mechanicalDriverActuatorCommand([0;-5*ones(4,1);0.5],1e6*ones(4,1), ...
                100*ones(4,1),-5*ones(4,1),0.5,0.01,p);
            testCase.verifyEqual(a.MotorTorque,zeros(4,1));
            testCase.verifyEqual(a.BrakeTorque,0.5*p.BrakeMaxTorque,AbsTol=1e-12);
            testCase.verifyFalse(a.RegenActive);
        end
        function disabledRegenerationBlocksForceAllocator(testCase)
            p=testCase.Prediction;p.EnableRegen=false;
            a=mechanicalDriverAllocate([-1000;0],1200*ones(4,1), ...
                100*ones(4,1),zeros(4,1),0.5,0.05,p);
            testCase.verifyEqual(a.RegenTorque,zeros(4,1));
            testCase.verifyGreaterThan(sum(a.BrakeTorque),0);
            testCase.verifyLessThan(abs(a.ForceResidual),2);
        end
        function tractionSwitchControlsSlipTorqueReduction(testCase,Enabled)
            p=testCase.Prediction;
            [motor,~,tc]=mechanicalDriverSlipProtection(5*ones(4,1),zeros(4,1), ...
                20*ones(4,1)/p.TireRadius,10*ones(4,1),800*ones(4,1),true(4,1),p,Enabled);
            testCase.verifyEqual(tc,Enabled);
            testCase.verifyEqual(motor,5*double(~Enabled)*ones(4,1),AbsTol=1e-12);
        end
        function vectoringSwitchControlsLeftRightTorque(testCase,Enabled)
            p=testCase.Prediction;p.EnableTV=Enabled;targets=[2;4;6;8];
            a=mechanicalDriverActuatorCommand([0;targets;0],1e6*ones(4,1), ...
                100*ones(4,1),targets,0.5,1,p);
            testCase.verifyEqual(a.MotorTorque(2)-a.MotorTorque(1),2*double(Enabled),AbsTol=1e-12);
            testCase.verifyEqual(a.MotorTorque(4)-a.MotorTorque(3),2*double(Enabled),AbsTol=1e-12);
            testCase.verifyEqual(sum(a.MotorTorque),sum(targets),AbsTol=1e-12);
        end
        function referenceSwitchesReachWrapperWorkspace(testCase,Enabled)
            cfg=createLapSimulationConfig();cfg.Driver.EnableTV=Enabled;cfg.Driver.EnableRegen=Enabled;
            in=Simulink.SimulationInput('FSAE_TorqueVectoring_ClosedLoop');
            [in,applied]=applyReferenceDriverConfiguration(in,cfg.Driver, ...
                struct('Track',struct('SampleDistance',0.5)),"FSAE_TorqueVectoring_ClosedLoop");
            testCase.verifyEqual(applied.ControlSwitches.TorqueVectoringEnableTV,Enabled);
            testCase.verifyEqual(applied.ControlSwitches.TorqueVectoringEnableRegen,Enabled);
            testCase.verifyEqual(ControlFeatureSwitchTest.variable(in,'TorqueVectoringEnableRegen', ...
                'TorqueVectoringPathTrackingDriver'),Enabled);
        end
        function brakingSwitchesReachBothPlantSelections(testCase,Enabled,DynamicsModel)
            cfg=createLapSimulationConfig();cfg.Track.Name="braking";cfg.Driver.Model="braking_test";
            cfg.Driver.EnableRegen=Enabled;cfg.Driver.EnableTC=Enabled;
            cfg.Vehicle.DynamicsModel=DynamicsModel;
            scenario=createLapScenario(cfg);
            [in,selection]=createLapSimulationInput(scenario,testCase.Parameters,cfg);
            driver=ControlFeatureSwitchTest.variable(in,'BrakingDriverConfig',selection.DriverModel);
            controller=ControlFeatureSwitchTest.variable(in,'MechanicalControlConfig','MechanicalControlVehicleController');
            testCase.verifyEqual(selection.TopModel,"FSAE_Braking_"+DynamicsModel);
            testCase.verifyEqual(driver.EnableRegen,Enabled);
            testCase.verifyEqual(driver.EnableTC,Enabled);
            testCase.verifyEqual(controller.Prediction.EnableRegen,Enabled);
        end
        function brakingDriverRequestsRegenerationOnlyWhenEnabled(testCase,Enabled)
            cfg=createLapSimulationConfig();cfg.Driver.EnableRegen=Enabled;
            braking=struct('TargetSpeed',10,'StandstillSpeed',0.05,'StandstillHoldTime',0.5);
            c=createBrakingTestDriverConfig(testCase.Parameters,testCase.Environment,cfg.Driver,braking);
            driver=BrakingTestDriver();driver.Config=c;
            testCase.addTeardown(@()release(driver));
            sensor=struct('PositionX',0,'PositionY',0,'Heading',0,'PoseValid',true, ...
                'PowertrainValid',true,'LongitudinalSpeed',10,'LateralSpeed',0);
            [command,~]=driver(struct(),sensor,struct('MotorSpeed',100*ones(4,1),'BatterySOC',0.5),true);
            testCase.verifyEqual(command.EnableRegen,Enabled);
            testCase.verifyEqual(any(command.MotorTorqueTargets<0),Enabled);
            testCase.verifyEqual(command.HydraulicBrakeFractionRequest,1);
        end
        function invalidSwitchFailsBeforeSimulation(testCase)
            cfg=createLapSimulationConfig();cfg.Driver.EnableRegen=1;
            testCase.verifyError(@()resolveDriverControlSwitches(cfg.Driver),'FSAE:Control:InvalidSwitch');
        end
    end
    methods (Static,Access=private)
        function value=variable(in,name,workspace)
            index=find(string({in.Variables.Name})==name & string({in.Variables.Workspace})==workspace,1,'last');
            assert(~isempty(index),'FSAE:Test:MissingSimulationVariable','Missing control variable.');
            value=in.Variables(index).Value;
        end
    end
end
