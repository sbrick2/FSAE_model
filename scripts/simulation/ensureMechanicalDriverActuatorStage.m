function [stage,report,batch] = ensureMechanicalDriverActuatorStage(p)
%ENSUREMECHANICALDRIVERSTAGE Compile/cache the nonlinear shooting Jacobian.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
[dependencies,~]=matlab.codetools.requiredFilesAndProducts(which('mechanicalDriverActuatorStage'));
dependencies=sort(dependencies);
digest=java.security.MessageDigest.getInstance('SHA-256');
digest.update(uint8([version,mexext,jsonencode(p)]));
for j=1:numel(dependencies),digest.update(uint8(fileread(dependencies{j})));end
signature=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
name=['mechanicalDriverActuatorStage_',signature(1:16)];
folder=fullfile(root,'cache','mechanical_driver',signature);
artifact=fullfile(folder,[name,'.',mexext]);
planDigest=java.security.MessageDigest.getInstance('SHA-256');
planDigest.update(uint8(signature));
[planDependencies,~]=matlab.codetools.requiredFilesAndProducts(which('planMechanicalActuatorMinimumTime'));
planDependencies=sort(planDependencies);
for j=1:numel(planDependencies),planDigest.update(uint8(fileread(planDependencies{j})));end
planSignature=lower(reshape(dec2hex(typecast(planDigest.digest(),'uint8'),2).',1,[]));
report=struct('Signature',signature,'PlanSignature',planSignature,'Compiled',false,'CompilationSeconds',0);
if ~isfile(artifact)
    assert(license('test','MATLAB_Coder'),'FSAE:MechanicalDriver:CodeGeneration', ...
        'The minimum-time planner requires MATLAB Coder for its shooting Jacobian.');
    if ~isfolder(folder),mkdir(folder);end
    codeConfig=coder.config('mex');codeConfig.GenerateReport=false;
    timer=tic;
    codegen('-config',codeConfig,'mechanicalDriverActuatorStage', ...
        '-args',{zeros(51,1),zeros(1,2),zeros(1,2),2*ones(1,2),2*ones(1,2),p,1,false}, ...
        '-d',folder,'-o',fullfile(folder,name));
    report.Compiled=true;report.CompilationSeconds=toc(timer);
end
addpath(folder,'-begin');stage=str2func(name);
if nargout>2
    batchDigest=java.security.MessageDigest.getInstance('SHA-256');
    batchDigest.update(uint8(signature));
    batchDigest.update(uint8(fileread(which('mechanicalDriverActuatorBatch'))));
    batchSignature=lower(reshape(dec2hex(typecast(batchDigest.digest(),'uint8'),2).',1,[]));
    batchName=['mechanicalDriverActuatorBatch_',batchSignature(1:16)];
    batchArtifact=fullfile(folder,[batchName,'.',mexext]);
    if ~isfile(batchArtifact)
        codeConfig=coder.config('mex');codeConfig.GenerateReport=false;
        matrix=coder.typeof(zeros(51,1),[51,Inf],[false,true]);
        road=coder.typeof(zeros(2,1),[2,Inf],[false,true]);
        counts=coder.typeof(ones(1,1),[1,Inf],[false,true]);
        timer=tic;
        codegen('-config',codeConfig,'mechanicalDriverActuatorBatch', ...
            '-args',{matrix,road,road,road,road,p,counts,0,false}, ...
            '-d',folder,'-o',fullfile(folder,batchName));
        report.Compiled=true;
        report.CompilationSeconds=report.CompilationSeconds+toc(timer);
    end
    batch=str2func(batchName);report.BatchSignature=batchSignature;
end
end

