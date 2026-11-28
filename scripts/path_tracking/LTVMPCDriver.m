classdef LTVMPCDriver < matlab.System
    %LTVMPCDRIVER Five-state scheduled bicycle MPC, direct actuator requests.
    properties (Nontunable)
        Config=struct()
    end
    properties (DiscreteState)
        PreviousIndex
        PreviousStation
        Station
        PreviousRack
        Controls
        ElapsedTicks
        OptimizationInfo
    end
    methods (Access=protected)
        function setupImpl(obj,~,~,~,~),resetImpl(obj);end
        function resetImpl(obj)
            obj.PreviousIndex=1;obj.PreviousStation=0;obj.Station=0;
            obj.PreviousRack=0;obj.Controls=zeros(2,12);obj.ElapsedTicks=0;
            obj.OptimizationInfo=[0;0;0;0;1];
        end
        function [command,debug]=stepImpl(obj,track,sensor,powertrain,reset)
            if reset,resetImpl(obj);end
            c=obj.Config;p=c.Prediction;dt=c.ControlSampleTime;
            command=struct('SteeringWheelAngleRequest',0.0,'SteeringRackAngleRequest',0.0, ...
                'LongitudinalAccelerationRequest',0.0,'DriveTorqueRequest',0.0, ...
                'BrakePressureRequest',0.0,'EnableTV',false,'EnableTC',c.EnableTC, ...
                'EnableRegen',c.EnableRegen,'EnableEnergyManagement',false,'DriverMode',uint8(2), ...
                'LongitudinalForceRequest',0.0,'YawMomentRequest',0.0,'UseForceRequests',true, ...
                'MotorTorqueTargets',zeros(4,1),'HydraulicBrakeFractionRequest',0.0,'UseActuatorRequests',true);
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
            valid=sensor.PoseValid && sensor.IMUValid && sensor.PowertrainValid && ...
                double(track.SampleCount)>=2 && track.SampleDistance>0 && ...
                all(isfinite([sensor.PositionX;sensor.PositionY;sensor.Heading; ...
                sensor.LongitudinalSpeed;sensor.LateralSpeed;sensor.YawRate; ...
                sensor.SteeringRackAngle;sensor.AccelX;sensor.AccelY;sensor.WheelSpeed; ...
                powertrain.MotorSpeed;powertrain.BatterySOC]));
            if ~valid
                command.SteeringRackAngleRequest=obj.PreviousRack;
                command.SteeringWheelAngleRequest=obj.PreviousRack;
                command.HydraulicBrakeFractionRequest=1;command.BrakePressureRequest=c.MaximumBrakePressure;
                command.LongitudinalAccelerationRequest=-c.MaximumDeceleration;
                obj.ElapsedTicks=0;obj.Controls=zeros(2,12);return
            end
            [index,f,px,py,heading,k,left,right]=mechanicalDriverProjectPose(track, ...
                sensor.PositionX,sensor.PositionY,obj.PreviousIndex,c);
            wrapped=(index-1+f)*track.SampleDistance;
            change=wrapped-obj.PreviousStation;
            if track.IsClosed
                length=double(track.SampleCount)*track.SampleDistance;
                change=change-length*round(change/length);
            end
            obj.Station=max(0,obj.Station+change);obj.PreviousStation=wrapped;obj.PreviousIndex=index;
            ey=-(sensor.PositionX-px)*sin(heading)+(sensor.PositionY-py)*cos(heading);
            psi=atan2(sin(sensor.Heading-heading),cos(sensor.Heading-heading));
            initial=[ey;psi;sensor.LateralSpeed;sensor.YawRate;max(0,sensor.LongitudinalSpeed)];
            t=ltvMPCPreview(track,obj.Station,initial(5),c);
            if obj.ElapsedTicks==0
                previous=[sensor.SteeringRackAngle;obj.Controls(2,1)];
                shift=c.Options.OptimizationSampleTime/c.Options.HorizonStep;
                for j=1:11
                    obj.Controls(:,j)=(1-shift)*obj.Controls(:,j)+shift*obj.Controls(:,j+1);
                end
                [obj.Controls,info]=ltvMPCControl(initial,previous,obj.Controls,t,c);
                obj.OptimizationInfo=[double(info.Feasible);info.ConstraintViolation; ...
                    info.ExitFlag;info.Iterations;double(info.FallbackActive)];
                debug.OptimizationUpdated=true;
            end
            rack=mechanicalDriverRackFromMeanSteer(obj.Controls(1,1),p);
            rack=min(c.MaximumSteeringAngle,max(-c.MaximumSteeringAngle,rack));
            rack=min(obj.PreviousRack+c.MaximumSteeringRate*dt,max(obj.PreviousRack-c.MaximumSteeringRate*dt,rack));
            acceleration=obj.Controls(2,1);
            % The predicted input is net acceleration; compensate planar drag
            % and body-coordinate v-dot = Fx/m + r*vy at the actuator boundary.
            relative=sensor.LongitudinalSpeed-(p.WindGlobal(1)*cos(sensor.Heading)+p.WindGlobal(2)*sin(sensor.Heading));
            drag=0.5*p.AirDensity*p.DragArea*relative*abs(relative);
            force=p.Mass*(acceleration-sensor.YawRate*sensor.LateralSpeed)+drag;
            motor=zeros(4,1);fraction=0;
            if force>=0
                motor(:)=force*p.TireRadius/(4*p.GearProduct);
            else
                [motor,fraction]=mechanicalDriverBrakeBlend(force, ...
                    powertrain.MotorSpeed,powertrain.BatterySOC,p);
            end
            motor=min(p.MotorTorqueLimit,max(-p.MotorTorqueLimit,motor));
            command.SteeringRackAngleRequest=rack;command.SteeringWheelAngleRequest=rack;
            command.LongitudinalAccelerationRequest=acceleration;
            command.LongitudinalForceRequest=force;command.MotorTorqueTargets=motor;
            command.DriveTorqueRequest=sum(motor);command.HydraulicBrakeFractionRequest=fraction;
            command.BrakePressureRequest=fraction*c.MaximumBrakePressure;
            obj.PreviousRack=rack;obj.ElapsedTicks=mod(obj.ElapsedTicks+1,c.OptimizationTicks);
            front=ey+p.FrontDistance*sin(psi);rear=ey-p.RearDistance*sin(psi);
            margin=min([left-front-c.FrontHalfEnvelope*abs(cos(psi)); ...
                right+front-c.FrontHalfEnvelope*abs(cos(psi)); ...
                left-rear-c.RearHalfEnvelope*abs(cos(psi));right+rear-c.RearHalfEnvelope*abs(cos(psi))]);
            debug.SafeSpeed=t.Speed(1);debug.LateralError=ey;debug.HeadingError=-psi;
            debug.BoundaryMargin=margin;debug.TargetCurvature=k;debug.LimitingCurvature=k;
            debug.LateralUtilization=abs(initial(5)*initial(4))/c.Options.MaximumLateralAcceleration;
            debug.ProjectedX=px;debug.ProjectedY=py;debug.StatePreviousIndex=index;
            debug.StatePreviousReferenceIndex=index;debug.StatePreviousSteering=rack;
            [minimumSpeed,where]=min(t.Speed);debug.PreviewBrakingDistance=t.Distance(where);
            debug.PreviewBrakingTargetSpeed=minimumSpeed;
            debug.PreviewBrakingDeceleration=max(0,-acceleration);debug.PreviewBrakingActive=acceleration<0;
            debug.PredictionFeasible=logical(obj.OptimizationInfo(1));debug.ConstraintViolation=obj.OptimizationInfo(2);
            debug.SolverExitFlag=obj.OptimizationInfo(3);debug.SQPIterations=obj.OptimizationInfo(4);
            debug.FallbackActive=logical(obj.OptimizationInfo(5));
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
            if strcmp(name,'Controls'),size=[2,12];end
            if strcmp(name,'OptimizationInfo'),size=[5,1];end
        end
    end
end
