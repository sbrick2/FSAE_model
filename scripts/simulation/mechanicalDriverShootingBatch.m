function [c,eq,jc,je] = mechanicalDriverShootingBatch(z,k,heading,left,right,p,steps,workers,derivatives)
%MECHANICALDRIVERSHOOTINGBATCH Evaluate independent shooting intervals.
% Generated code uses local OpenMP threads without a MATLAB parallel pool.
% Set workers=0 for serial execution, derivatives=false for residuals only.
%#codegen
count=size(z,2);
c=zeros(28,count);eq=zeros(22,count);
jc=zeros(28,48,count);je=zeros(22,48,count);
parfor (j=1:count,workers)
    [c(:,j),eq(:,j),jc(:,:,j),je(:,:,j)]=mechanicalDriverCollocationStage( ...
        z(:,j),k(:,j).',heading(:,j).',left(:,j).',right(:,j).',p,steps(j),derivatives);
end
end
