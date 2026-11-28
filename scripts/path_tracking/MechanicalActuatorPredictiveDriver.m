classdef MechanicalActuatorPredictiveDriver < matlab.System
    %MECHANICALPREDICTIVEDRIVER Global minimum-time guide and joint nonlinear MPC.
    properties (Nontunable)
        Config=struct()
    end
    properties (DiscreteState)
        PreviousIndex
        PreviousStation
        Station
        BodyState
        Controls
        ElapsedTicks
        PreviousRack
        OptimizationInfo
    end
    methods (Access=protected)
        function setupImpl(obj,~,~,~,~)
            assert(obj.Config.PlanAccepted,'FSAE:MechanicalDriver:NoPlan', ...
                'Prepare the nonlinear driver through createLapSimulationInput.');
            resetImpl(obj);
        end
        function resetImpl(obj)
            obj.PreviousIndex=1;obj.PreviousStation=0;obj.Station=0;
            obj.BodyState=zeros(6,1);
            obj.Controls=zeros(6,16);obj.ElapsedTicks=0;obj.PreviousRack=0;
            obj.OptimizationInfo=zeros(7,1);
        end
        function [command,debug]=stepImpl(obj,track,sensor,powertrain,reset)
            if reset,resetImpl(obj);end
            p=obj.Config.Prediction;dt=obj.Config.ControlSampleTime;
            command=struct('SteeringWheelAngleRequest',0.0,'SteeringRackAngleRequest',0.0, ...
                'LongitudinalAccelerationRequest',0.0,'DriveTorqueRequest',0.0, ...
                'BrakePressureRequest',0.0,'EnableTV',logical(obj.Config.EnableTV), ...
                'EnableTC',logical(obj.Config.EnableTC),'EnableRegen',logical(obj.Config.EnableRegen), ...
                'EnableEnergyManagement',false,'DriverMode',uint8(2), ...
                'LongitudinalForceRequest',0.0,'YawMomentRequest',0.0,'UseForceRequests',true, ...
                'MotorTorqueTargets',zeros(4,1),'HydraulicBrakeFractionRequest',0.0, ...
                'UseActuatorRequests',true);
            debug=struct('SafeSpeed',0.0,'LateralError',0.0,'HeadingError',0.0, ...
                'BoundaryMargin',0.0,'TargetCurvature',0.0,'LimitingCurvature',0.0, ...
                'LateralUtilization',0.0,'ProjectedX',0.0,'ProjectedY',0.0, ...
                'ResetActive',logical(reset),'StatePreviousIndex',obj.PreviousIndex, ...
                'StatePreviousReferenceIndex',obj.PreviousIndex,'StatePreviousSteering',obj.PreviousRack, ...
                'StateSpeedIntegrator',0.0,'PreviewBrakingDeceleration',0.0, ...
                'PreviewBrakingDistance',0.0,'PreviewBrakingTargetSpeed',0.0, ...
                'PreviewBrakingActive',false,'PredictionFeasible',false, ...
                'ConstraintViolation',0.0,'SolverExitFlag',0.0,'SQPIterations',0.0, ...
                'FallbackActive',true,'OptimizationUpdated',false);
            valid=sensor.PoseValid && sensor.IMUValid && ...
                double(track.SampleCount)>=2 && all(isfinite([sensor.PositionX; ...
                sensor.PositionY;sensor.Heading;sensor.LongitudinalSpeed; ...
                sensor.LateralSpeed;sensor.YawRate;sensor.AccelX;sensor.AccelY; ...
                sensor.SteeringRackAngle;sensor.WheelSpeed; ...
                powertrain.MotorTorqueActual;powertrain.BatterySOC]));
            if ~valid
                command.LongitudinalForceRequest=-p.Mass*p.Gravity;
                command.LongitudinalAccelerationRequest=-p.Gravity;
                command.HydraulicBrakeFractionRequest=1;command.BrakePressureRequest=obj.Config.MaximumBrakePressure;
                obj.ElapsedTicks=0;
                return
            end
            [index,f,px,py,heading,k,~,~]=mechanicalDriverProjectPose(track, ...
                sensor.PositionX,sensor.PositionY,obj.PreviousIndex,obj.Config);
            wrapped=(index-1+f)*double(track.SampleDistance);
            change=wrapped-obj.PreviousStation;
            length=double(track.SampleCount)*double(track.SampleDistance);
            if track.IsClosed,change=change-length*round(change/length);end
            obj.Station=max(0,obj.Station+change);obj.PreviousStation=wrapped;
            obj.PreviousIndex=index;
            ey=-(sensor.PositionX-px)*sin(heading)+(sensor.PositionY-py)*cos(heading);
            psi=atan2(sin(sensor.Heading-heading),cos(sensor.Heading-heading));
            trajectory=mechanicalDriverActuatorLocalTrajectory(track,obj.Station,sensor.LongitudinalSpeed,obj.Config);
            [body,contact]=mechanicalDriverContactEstimate(obj.BodyState,sensor,dt,p);
            initial=zeros(26,1);
            initial(1:5)=[ey;psi;sensor.LateralSpeed;sensor.YawRate;max(0,sensor.LongitudinalSpeed)];
            initial(7:12)=obj.BodyState;initial(13:16)=powertrain.MotorTorqueActual;
            initial(17)=powertrain.BatterySOC;initial(18)=contact.RackAngle;
            % The native plant applies the rate-limited command directly.
            % Feedback therefore includes the lower controller's slip action.
            initial(19:22)=min(p.MotorTorqueLimit,max(-p.MotorTorqueLimit, ...
                powertrain.MotorTorqueActual));
            initial(23:26)=sensor.WheelSpeed;
            unstableRear=mechanicalDriverUnstableRearContact(contact,p);
            if obj.ElapsedTicks>=2 && obj.OptimizationInfo(1)==0
                % A disturbed, infeasible horizon needs fresher feedback than
                % the nominal 10 Hz schedule. Spend the extra solve only in
                % recovery and shift by the time actually applied.
                obj.Controls=mechanicalDriverShiftActuatorControls(obj.Controls, ...
                    obj.ElapsedTicks*dt/p.HorizonStep);
                obj.ElapsedTicks=0;
            end
            if obj.ElapsedTicks==0 && ~unstableRear
                [~,controls,info]=mechanicalDriverActuatorNMPC(initial,obj.Controls,trajectory,p);
                obj.Controls=controls;
                obj.OptimizationInfo=[double(info.Feasible);info.ConstraintViolation; ...
                    info.ExitFlag;info.SQPIterations;info.Slack;double(info.FallbackActive);info.Cost];
                debug.OptimizationUpdated=true;
            end
            coordinate=obj.ElapsedTicks*dt/p.HorizonStep;
            stage=min(16,floor(coordinate)+1);
            % Prediction holds each input; actuator slew supplies smoothing.
            u=obj.Controls(:,stage);
            if unstableRear
                % Fast measured-state recovery takes priority over an old
                % infeasible sequence. Allocate reachable torque targets;
                % the native controller applies the physical slew/TC/ABS.
                u=mechanicalDriverActuatorBackupCommand(initial,trajectory,p,p.HorizonStep);
                obj.OptimizationInfo(1)=0;obj.OptimizationInfo(6)=1;
            end
            rack=min(obj.PreviousRack+p.MaximumSteeringRate*dt, ...
                max(obj.PreviousRack-p.MaximumSteeringRate*dt,u(1)));
            command.SteeringRackAngleRequest=rack;command.SteeringWheelAngleRequest=rack;
            wheelForce=u(2:5)*p.GearProduct/p.TireRadius-p.BrakeMaxTorque*min(1,max(0,u(6)))/p.TireRadius;
            totalForce=sum(wheelForce);
            command.LongitudinalForceRequest=totalForce;command.YawMomentRequest=-p.CornerY.'*wheelForce;
            command.LongitudinalAccelerationRequest=totalForce/p.Mass;
            command.DriveTorqueRequest=sum(u(2:5));command.MotorTorqueTargets=u(2:5);
            command.HydraulicBrakeFractionRequest=min(1,max(0,u(6)));
            command.BrakePressureRequest=command.HydraulicBrakeFractionRequest*obj.Config.MaximumBrakePressure;
            obj.PreviousRack=rack;
            obj.BodyState=body;
            obj.ElapsedTicks=obj.ElapsedTicks+1;
            if obj.ElapsedTicks>=obj.Config.OptimizationTicks
                shift=p.OptimizationSampleTime/p.HorizonStep;
                obj.Controls=mechanicalDriverShiftActuatorControls(obj.Controls,shift);
                obj.ElapsedTicks=0;
            end
            minimumMargin=realmax;
            cornerX=[p.FrontDistance;p.FrontDistance;-p.RearDistance;-p.RearDistance];
            cornerY=[p.FrontHalfEnvelope;-p.FrontHalfEnvelope;p.RearHalfEnvelope;-p.RearHalfEnvelope];
            for j=1:4
                x=sensor.PositionX+cornerX(j)*cos(sensor.Heading)-cornerY(j)*sin(sensor.Heading);
                y=sensor.PositionY+cornerX(j)*sin(sensor.Heading)+cornerY(j)*cos(sensor.Heading);
                [~,~,qx,qy,angle,~,left,right]=mechanicalDriverProjectPose(track,x,y,index,obj.Config);
                offset=-(x-qx)*sin(angle)+(y-qy)*cos(angle);
                minimumMargin=min(minimumMargin,min(left-offset,right+offset));
            end
            debug.SafeSpeed=trajectory.Speed(1);debug.LateralError=ey;debug.HeadingError=-psi;
            debug.BoundaryMargin=minimumMargin;debug.TargetCurvature=k;debug.LimitingCurvature=k;
            debug.LateralUtilization=min(1,abs(sensor.LongitudinalSpeed*sensor.YawRate)/ ...
                max(sum(contact.NormalLoad)*max(p.Friction)/p.Mass,1));
            debug.ProjectedX=px;debug.ProjectedY=py;debug.StatePreviousIndex=index;
            debug.StatePreviousReferenceIndex=index;debug.StatePreviousSteering=rack;
            [minimumSpeed,where]=min(trajectory.Speed);
            debug.PreviewBrakingDistance=(where-1)*trajectory.Spacing;
            debug.PreviewBrakingTargetSpeed=minimumSpeed;
            debug.PreviewBrakingDeceleration=max(0,-totalForce/p.Mass);
            debug.PreviewBrakingActive=totalForce<-1;
            debug.PredictionFeasible=logical(obj.OptimizationInfo(1));
            debug.ConstraintViolation=obj.OptimizationInfo(2);debug.SolverExitFlag=obj.OptimizationInfo(3);
            debug.SQPIterations=obj.OptimizationInfo(4);debug.FallbackActive=logical(obj.OptimizationInfo(6));
        end
        function [a,b]=getOutputSizeImpl(~),a=[1,1];b=[1,1];end
        function [a,b]=getOutputDataTypeImpl(~),a='MechanicalDriverCommandBus';b='MechanicalDriverDebugBus';end
        function [a,b]=isOutputComplexImpl(~),a=false;b=false;end
        function [a,b]=isOutputFixedSizeImpl(~),a=true;b=true;end
        function result=getSampleTimeImpl(obj)
            result=createSampleTime(obj,'Type','Discrete','SampleTime',obj.Config.ControlSampleTime);
        end
        function [size,type,complex]=getDiscreteStateSpecificationImpl(~,name)
            size=[1,1];type='double';complex=false;
            if strcmp(name,'BodyState'),size=[6,1];end
            if strcmp(name,'Controls'),size=[6,16];end
            if strcmp(name,'OptimizationInfo'),size=[7,1];end
        end
    end
end

