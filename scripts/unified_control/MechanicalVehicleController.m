classdef MechanicalVehicleController < matlab.System
    %MECHANICALVEHICLECONTROLLER Shared physical allocation, without a second yaw loop.
    properties (Nontunable)
        Config=struct()
    end
    properties (DiscreteState)
        PreviousCommand
        BodyState
    end
    methods (Access=protected)
        function setupImpl(obj,~,~,~),resetImpl(obj);end
        function resetImpl(obj),obj.PreviousCommand=zeros(4,1);obj.BodyState=zeros(6,1);end
        function [actuator,debug]=stepImpl(obj,command,sensor,powertrain)
            p=obj.Config.Prediction;dt=obj.Config.ControlSampleTime;
            imuValid=(~isfield(sensor,'IMUValid') || logical(sensor.IMUValid));
            sensorFinite=isfinite(sensor.LongitudinalSpeed) && isfinite(sensor.LateralSpeed) && ...
                isfinite(sensor.YawRate) && isfinite(sensor.AccelX) && isfinite(sensor.AccelY) && ...
                isfinite(sensor.Heading) && isfinite(sensor.SteeringRackAngle);
            powertrainFinite=all(isfinite(powertrain.MotorSpeed)) && isfinite(powertrain.BatterySOC);
            safeSensor=sensor;
            safeSensor.IMUValid=imuValid && sensorFinite;
            if ~sensorFinite
                safeSensor.LongitudinalSpeed=0.0;
                safeSensor.LateralSpeed=0.0;
                safeSensor.YawRate=0.0;
                safeSensor.Heading=0.0;
                safeSensor.SteeringRackAngle=0.0;
                safeSensor.AccelX=0.0;
                safeSensor.AccelY=0.0;
            end
            [body,contact]=mechanicalDriverContactEstimate(obj.BodyState,safeSensor,dt,p);
            if all(isfinite(body))
                obj.BodyState=body;
            end
            request=[p.Mass*command.LongitudinalAccelerationRequest;0];
            if command.UseForceRequests
                request=[command.LongitudinalForceRequest;command.YawMomentRequest];
            end
            if ~all(isfinite(request)),request=zeros(2,1);end
            if ~command.EnableTV,request(2)=0;end
            soc=1.0;
            if powertrainFinite && command.EnableRegen
                soc=powertrain.BatterySOC;
            end
            safeMotorSpeed=powertrain.MotorSpeed;
            if ~all(isfinite(safeMotorSpeed)),safeMotorSpeed=zeros(4,1);end
            enabled=logical(sensor.PoseValid) && logical(sensor.PowertrainValid) && ...
                imuValid && sensorFinite && powertrainFinite && command.DriverMode==uint8(2);
            if command.UseActuatorRequests
                targets=command.MotorTorqueTargets;
                if ~all(isfinite(targets)),targets=zeros(4,1);end
                if ~command.EnableTV
                    targets(1:2)=mean(targets(1:2));targets(3:4)=mean(targets(3:4));
                end
                brakeFrac=command.HydraulicBrakeFractionRequest;
                if ~isfinite(brakeFrac),brakeFrac=0.0;end
                u=[command.SteeringRackAngleRequest;targets;brakeFrac];
                a=mechanicalDriverActuatorCommand(u,contact.Capacity,safeMotorSpeed, ...
                    obj.PreviousCommand,soc,dt,p);
            else
                a=mechanicalDriverAllocate(request,contact.Capacity,safeMotorSpeed, ...
                    obj.PreviousCommand,soc,dt,p);
            end
            motor=a.MotorTorque;brake=a.BrakeTorque;
            % Measured slip feedback covers wheel rotational transients which
            % the compact steady-slip predictor deliberately eliminates.
            [motor,brake,tc,absActive]=mechanicalDriverSlipProtection(motor,brake, ...
                sensor.WheelSpeed,contact.GroundSpeed,contact.NormalLoad, ...
                sensor.WheelSpeedValid,p,command.EnableTC);
            controllerMode=uint8(2);
            enableActuation=enabled;
            if ~enabled
                motor=zeros(4,1);
                emergencyBrakeFrac=command.HydraulicBrakeFractionRequest;
                if isfinite(emergencyBrakeFrac) && emergencyBrakeFrac>0.0
                    brake=min(1.0,emergencyBrakeFrac)*p.BrakeMaxTorque;
                    enableActuation=true;
                    controllerMode=uint8(3);
                else
                    brake=zeros(4,1);
                    controllerMode=uint8(0);
                end
            elseif ~all(logical(sensor.WheelSpeedValid))
                controllerMode=uint8(3);
            end
            if any(~isfinite(motor)) || any(~isfinite(brake))
                motor=zeros(4,1);
                brake=zeros(4,1);
                enableActuation=false;
                controllerMode=uint8(3);
            end
            obj.PreviousCommand=motor;
            power=sum(max(motor.*safeMotorSpeed,0))/p.InverterEfficiency+ ...
                sum(min(motor.*safeMotorSpeed,0))*p.InverterEfficiency;
            force=motor*p.GearProduct/p.TireRadius-brake/p.TireRadius;
            safeRack=command.SteeringRackAngleRequest;
            if ~isfinite(safeRack),safeRack=0.0;end
            actuator=struct('SteeringRackAngleRequest',safeRack, ...
                'MotorTorqueRequest',motor,'FrictionBrakeTorqueRequest',brake, ...
                'RegenTorqueRequest',max(0,-motor),'TotalPowerRequest',power, ...
                'ControllerMode',controllerMode,'EnableActuation',logical(enableActuation));
            reference=safeSensor.LongitudinalSpeed*tan(safeRack)/p.Wheelbase;
            debug=struct('ReferenceYawRate',reference,'YawRateError',reference-safeSensor.YawRate, ...
                'DesiredLongitudinalForce',request(1),'DesiredYawMoment',request(2), ...
                'AllocatedYawMoment',-p.CornerY.'*force,'WheelTorqueUnconstrained',a.UnconstrainedTorque, ...
                'TVActive',logical(command.EnableTV && enabled),'TCActive',logical(tc), ...
                'RegenActive',logical(any(motor<0) && enabled),'EnergyManagementActive',false, ...
                'ControllerSaturated',logical(a.Limited || tc || absActive));
        end
        function [a,b]=getOutputSizeImpl(~),a=[1,1];b=[1,1];end
        function [a,b]=getOutputDataTypeImpl(~),a='ActuatorCommandBus';b='ControllerDebugBus';end
        function [a,b]=isOutputComplexImpl(~),a=false;b=false;end
        function [a,b]=isOutputFixedSizeImpl(~),a=true;b=true;end
        function result=getSampleTimeImpl(obj)
            result=createSampleTime(obj,'Type','Discrete','SampleTime',obj.Config.ControlSampleTime);
        end
        function [size,type,complex]=getDiscreteStateSpecificationImpl(~,name)
            size=[4,1];type='double';complex=false;
            if strcmp(name,'BodyState'),size=[6,1];end
        end
    end
end
