classdef BrakingTestDriver < matlab.System
    %BRAKINGTESTDRIVER Full throttle, latched speed trigger, full brake hold.
    properties (Nontunable)
        Config = struct()
    end
    properties (DiscreteState)
        Phase
        StandstillTicks
    end
    methods (Access=protected)
        function setupImpl(obj,~,~,~,~), resetImpl(obj); end
        function resetImpl(obj), obj.Phase=0; obj.StandstillTicks=0; end
        function [command,debug] = stepImpl(obj,~,sensor,powertrain,reset)
            if reset, resetImpl(obj); end
            c=obj.Config; p=c.Prediction;
            command=struct('SteeringWheelAngleRequest',0.0,'SteeringRackAngleRequest',0.0, ...
                'LongitudinalAccelerationRequest',0.0,'DriveTorqueRequest',0.0, ...
                'BrakePressureRequest',0.0,'EnableTV',false,'EnableTC',c.EnableTC, ...
                'EnableRegen',c.EnableRegen,'EnableEnergyManagement',false,'DriverMode',uint8(2), ...
                'LongitudinalForceRequest',0.0,'YawMomentRequest',0.0,'UseForceRequests',true, ...
                'MotorTorqueTargets',zeros(4,1),'HydraulicBrakeFractionRequest',0.0, ...
                'UseActuatorRequests',true);
            laneHalfWidth=1.5;
            if isfield(c,'LaneHalfWidth') && isfinite(c.LaneHalfWidth) && c.LaneHalfWidth>0
                laneHalfWidth=c.LaneHalfWidth;
            end
            debug=struct('SafeSpeed',c.TargetSpeed,'LateralError',sensor.PositionY, ...
                'HeadingError',-sensor.Heading,'BoundaryMargin',laneHalfWidth-abs(sensor.PositionY), ...
                'TargetCurvature',0.0,'LimitingCurvature',0.0,'LateralUtilization',0.0, ...
                'ProjectedX',sensor.PositionX,'ProjectedY',0.0,'ResetActive',logical(reset), ...
                'StatePreviousIndex',1.0,'StatePreviousReferenceIndex',1.0, ...
                'StatePreviousSteering',0.0,'StateSpeedIntegrator',0.0, ...
                'PreviewBrakingDeceleration',0.0,'PreviewBrakingDistance',0.0, ...
                'PreviewBrakingTargetSpeed',0.0,'PreviewBrakingActive',false, ...
                'PredictionFeasible',true,'ConstraintViolation',0.0,'SolverExitFlag',0.0, ...
                'SQPIterations',0.0,'FallbackActive',false,'OptimizationUpdated',false);
            valid=sensor.PoseValid && sensor.PowertrainValid && ...
                isfinite(sensor.LongitudinalSpeed) && isfinite(sensor.LateralSpeed);
            if ~valid
                command.DriverMode=uint8(0);
                obj.StandstillTicks=0;
                return
            end
            if obj.Phase==0 && sensor.LongitudinalSpeed>=c.TargetSpeed
                obj.Phase=1;
            end
            isStandstill = hypot(sensor.LongitudinalSpeed, sensor.LateralSpeed) <= c.StandstillSpeed;
            if obj.Phase==0
                command.MotorTorqueTargets(:)=p.MotorTorqueLimit;
                command.DriveTorqueRequest=4*p.MotorTorqueLimit;
                command.LongitudinalForceRequest=4*p.MotorTorqueLimit*p.GearProduct/p.TireRadius;
            else
                command.HydraulicBrakeFractionRequest=1;
                command.BrakePressureRequest=c.MaximumBrakePressure;
                command.LongitudinalForceRequest=-sum(p.BrakeMaxTorque)/p.TireRadius;
                if c.EnableRegen && obj.Phase==1 && ~isStandstill
                    [command.MotorTorqueTargets,~]=mechanicalDriverBrakeBlend( ...
                        command.LongitudinalForceRequest-4*p.MotorTorqueLimit*p.GearProduct/p.TireRadius, ...
                        powertrain.MotorSpeed,powertrain.BatterySOC,p);
                else
                    command.MotorTorqueTargets(:)=0.0;
                end
                command.DriveTorqueRequest=sum(command.MotorTorqueTargets);
                command.LongitudinalForceRequest=command.LongitudinalForceRequest+ ...
                    command.DriveTorqueRequest*p.GearProduct/p.TireRadius;
                debug.SafeSpeed=0;
                debug.PreviewBrakingActive=true;
                debug.PreviewBrakingDeceleration=-command.LongitudinalForceRequest/p.Mass;
                if isStandstill
                    obj.StandstillTicks=obj.StandstillTicks+1;
                else
                    obj.StandstillTicks=0;
                end
                if obj.StandstillTicks*c.ControlSampleTime>=c.StandstillHoldTime
                    obj.Phase=2;
                end
            end
            command.LongitudinalAccelerationRequest=command.LongitudinalForceRequest/p.Mass;
        end
        function [a,b]=getOutputSizeImpl(~), a=[1,1]; b=[1,1]; end
        function [a,b]=getOutputDataTypeImpl(~), a='MechanicalDriverCommandBus'; b='MechanicalDriverDebugBus'; end
        function [a,b]=isOutputComplexImpl(~), a=false; b=false; end
        function [a,b]=isOutputFixedSizeImpl(~), a=true; b=true; end
        function result=getSampleTimeImpl(obj)
            result=createSampleTime(obj,'Type','Discrete','SampleTime',obj.Config.ControlSampleTime);
        end
        function [size,type,complex]=getDiscreteStateSpecificationImpl(~,~)
            size=[1,1]; type='double'; complex=false;
        end
    end
end
