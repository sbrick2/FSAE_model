classdef AdaptivePredictiveDriver < matlab.System
    %ADAPTIVEPREDICTIVEDRIVER Discrete bus interface for joint predictive driving.
    properties (Nontunable)
        Config = struct()
    end
    properties (DiscreteState)
        PreviousIndex
        PreviousReferenceIndex
        PreviousSteering
        PredictiveControls
    end
    methods (Access=protected)
        function setupImpl(obj,~,~,~,~)
            resetImpl(obj);
        end
        function resetImpl(obj)
            obj.PreviousIndex=1.0;
            obj.PreviousReferenceIndex=1.0;
            obj.PreviousSteering=0.0;
            obj.PredictiveControls=zeros(2,16);
        end
        function [command,debug]=stepImpl(obj,track,sensor,powertrain,reset)
            if reset
                resetImpl(obj);
            end
            state=struct('PreviousIndex',obj.PreviousIndex, ...
                'PreviousReferenceIndex',obj.PreviousReferenceIndex, ...
                'PreviousSteering',obj.PreviousSteering, ...
                'SpeedIntegrator',0.0,'PredictiveControls',obj.PredictiveControls);
            [command,next,debug]=fsaeAdaptiveAutocrossDriverCore( ...
                track,sensor,powertrain,state,obj.Config,reset);
            obj.PreviousIndex=next.PreviousIndex;
            obj.PreviousReferenceIndex=next.PreviousReferenceIndex;
            obj.PreviousSteering=next.PreviousSteering;
            obj.PredictiveControls=next.PredictiveControls;

        end
        function [a,b]=getOutputSizeImpl(~)
            a=[1,1]; b=[1,1];
        end
        function [a,b]=getOutputDataTypeImpl(~)
            a='DriverCommandBus'; b='DriverDebugBus';
        end
        function [a,b]=isOutputComplexImpl(~)
            a=false; b=false;
        end
        function [a,b]=isOutputFixedSizeImpl(~)
            a=true; b=true;
        end
        function result=getSampleTimeImpl(obj)
            result=createSampleTime(obj,'Type','Discrete', ...
                'SampleTime',obj.Config.ControlSampleTime);
        end
        function [a,b,c]=getDiscreteStateSpecificationImpl(~,name)
            a=[1,1]; b='double'; c=false;
            if strcmp(name,'PredictiveControls')
                a=[2,16];
            end
        end
        function [a,b,c,d]=getInputNamesImpl(~)
            a='TrackData'; b='Sensor'; c='PowertrainState'; d='Reset';
        end
        function [a,b]=getOutputNamesImpl(~)
            a='DriverCommand'; b='DriverDebug';
        end
    end
end
