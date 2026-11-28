classdef MechanicalDriverOptimizationTest < matlab.unittest.TestCase
    % Independent KKT checks must distinguish physical and artificial bounds.
    methods (Test)
        function optimumAtPhysicalBoundIsCertified(testCase)
            [x,~,flag,out]=solveMechanicalSparseSQP(@linearCost,@inactiveConstraint, ...
                0.9,0,1,MaximumIterations=20);
            testCase.verifyGreaterThan(flag,0);
            testCase.verifyEqual(x,1,AbsTol=1e-6);
            testCase.verifyLessThanOrEqual(out.firstorderopt,1e-2);
        end
        function trustBoundaryCannotCertifyAnInteriorPoint(testCase)
            [x,~,flag,out]=solveMechanicalSparseSQP(@linearCost,@inactiveConstraint, ...
                0,-100,100,MaximumIterations=2);
            testCase.verifyLessThan(x,10);
            testCase.verifyLessThanOrEqual(flag,0);
            testCase.verifyGreaterThan(out.firstorderopt,0.5);
        end
    end
end
function [cost,g]=linearCost(x)
cost=-x;g=-1;
end
function [c,eq,jc,je]=inactiveConstraint(x)
c=-1;eq=zeros(0,1);jc=sparse(numel(x),1);je=sparse(numel(x),0);
end
