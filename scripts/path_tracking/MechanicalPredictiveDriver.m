classdef MechanicalPredictiveDriver < matlab.System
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
            obj.Controls=zeros(3,16);obj.ElapsedTicks=0;obj.PreviousRack=0;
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
                'UseActuatorRequests',false);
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
                sensor.SteeringRackAngle;powertrain.MotorTorqueActual;powertrain.BatterySOC]));
            if ~valid
                command.LongitudinalForceRequest=-p.Mass*p.Gravity;
                command.LongitudinalAccelerationRequest=-p.Gravity;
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
            trajectory=mechanicalDriverLocalTrajectory(track,obj.Station,sensor.LongitudinalSpeed,obj.Config);
            initial=zeros(22,1);
            initial(1:5)=[ey;psi;sensor.LateralSpeed;sensor.YawRate;max(0,sensor.LongitudinalSpeed)];
            initial(7:12)=obj.BodyState;initial(13:16)=powertrain.MotorTorqueActual;
            initial(17)=powertrain.BatterySOC;initial(18)=sensor.SteeringRackAngle;
            % The native plant applies the rate-limited command directly.
            % Feedback therefore includes the lower controller's slip action.
            initial(19:22)=min(p.MotorTorqueLimit,max(-p.MotorTorqueLimit, ...
                powertrain.MotorTorqueActual));
            if obj.ElapsedTicks==0
                [~,controls,info]=mechanicalDriverNMPC(initial,obj.Controls,trajectory,p);
                obj.Controls=controls;
                obj.OptimizationInfo=[double(info.Feasible);info.ConstraintViolation; ...
                    info.ExitFlag;info.SQPIterations;info.Slack;double(info.FallbackActive);info.Cost];
                debug.OptimizationUpdated=true;
            end
            coordinate=obj.ElapsedTicks*dt/p.HorizonStep;
            stage=min(15,floor(coordinate)+1);fraction=min(1,coordinate-floor(coordinate));
            u=obj.Controls(:,stage)+fraction*(obj.Controls(:,stage+1)-obj.Controls(:,stage));
            rack=min(obj.PreviousRack+p.MaximumSteeringRate*dt, ...
                max(obj.PreviousRack-p.MaximumSteeringRate*dt,u(1)));
            command.SteeringRackAngleRequest=rack;command.SteeringWheelAngleRequest=rack;
            command.LongitudinalForceRequest=u(2);command.YawMomentRequest=u(3);
            command.LongitudinalAccelerationRequest=u(2)/p.Mass;
            command.BrakePressureRequest=max(0,-u(2)/p.Mass)*obj.Config.BrakePressurePerAcceleration;
            obj.PreviousRack=rack;
            [body,contact]=mechanicalDriverContactEstimate(obj.BodyState,sensor,dt,p);
            obj.BodyState=body;
            obj.ElapsedTicks=obj.ElapsedTicks+1;
            if obj.ElapsedTicks>=obj.Config.OptimizationTicks
                shift=p.OptimizationSampleTime/p.HorizonStep;
                old=obj.Controls;
                for j=1:16
                    position=min(16,j+shift);lo=floor(position);hi=min(16,lo+1);
                    obj.Controls(:,j)=old(:,lo)+(position-lo)*(old(:,hi)-old(:,lo));
                end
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
            debug.PreviewBrakingDeceleration=max(0,-u(2)/p.Mass);
            debug.PreviewBrakingActive=u(2)<-1;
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
            if strcmp(name,'Controls'),size=[3,16];end
            if strcmp(name,'OptimizationInfo'),size=[7,1];end
        end
    end
end
