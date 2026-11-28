function [x,cost,exitflag,output] = solveMechanicalSparseSQP(objective,constraints,x,lower,upper,options)
%SOLVEMECHANICALSPARSESQP Sparse elastic SQP with nonlinear merit checks.
% A bounded elastic subproblem supplies a direction, not an accepted plan.
% Termination requires physical feasibility and a independently evaluated
% projected Lagrangian gradient; artificial trust bounds are excluded.
arguments
    objective (1,1) function_handle
    constraints (1,1) function_handle
    x (:,1) double
    lower (:,1) double
    upper (:,1) double
    options.MaximumIterations (1,1) double = 200
    options.MaximumSolveSeconds (1,1) double = Inf
    options.ConstraintTolerance (1,1) double = 1e-3
    options.OptimalityTolerance (1,1) double = 1e-2
    options.OutputFcn = []
end
clock=tic;n=numel(x);diagonal=ones(n,1);trust=1;penalty=1000;
exitflag=0;optimality=Inf;calls=0;stepSize=0;previous=struct();
qpOptions=optimoptions('quadprog','Algorithm','interior-point-convex', ...
    'Display','off','MaxIterations',100,'ConstraintTolerance',1e-8, ...
    'OptimalityTolerance',1e-7);
for iteration=0:options.MaximumIterations
    [cost,g]=objective(x);[c,eq,jc,je]=constraints(x);calls=calls+1;
    violation=max([0;c;abs(eq);lower-x;x-upper]);
    assert(all(isfinite([cost;g;c;eq;nonzeros(jc);nonzeros(je)])), ...
        'FSAE:MechanicalDriver:NonfiniteSQP','Nonfinite shooting residual or derivative.');
    nc=numel(c);ne=numel(eq);
    if isfield(previous,'Step')
        y=g+jc*previous.Inequality+je*previous.Equality-previous.Gradient;
        s=previous.Step;hs=diagonal.*s;shs=s.'*hs;sy=s.'*y;
        if shs>1e-14
            if sy<0.2*shs
                theta=0.8*shs/(shs-sy);y=theta*y+(1-theta)*hs;sy=s.'*y;
            end
            diagonal=max(1e-3,min(1e3,diagonal-hs.^2/shs+y.^2/sy));
        end
    end
    A=[jc.' sparse(-ones(nc,1))];b=-c;
    Aeq=[je.' sparse(ne,1)];
    H=blkdiag(spdiags(diagonal,0,n,n),100);
    qpLower=[max(lower-x,-trust);0];qpUpper=[min(upper-x,trust);Inf];
    remaining=options.MaximumSolveSeconds-toc(clock);
    if remaining<=0,exitflag=-1;break;end
    currentOptions=optimoptions(qpOptions,'MaxTime',remaining);
    [direction,~,qpFlag,~,multipliers]=quadprog(H,[g;penalty],A,b,Aeq,-eq, ...
        qpLower,qpUpper,[],currentOptions);
    if qpFlag<=0 && options.MaximumSolveSeconds-toc(clock)>0
        % A diagonal quasi-Newton model can become ill conditioned. Retry
        % with a positive identity metric before declaring a direction failure.
        diagonal=ones(n,1);previous=struct();H=blkdiag(speye(n),100);
        currentOptions=optimoptions(qpOptions,'MaxTime',options.MaximumSolveSeconds-toc(clock));
        [direction,~,qpFlag,~,multipliers]=quadprog(H,[g;penalty],A,b,Aeq,-eq, ...
            qpLower,qpUpper,[],currentOptions);
    end
    if qpFlag<=0 || any(~isfinite(direction))
        exitflag=-3;break;
    end
    inequality=multipliers.ineqlin(1:nc);
    equality=multipliers.eqlin;
    lagrangian=g+jc*inequality+je*equality;
    % Only real hardware bounds contribute to the KKT certificate. Their
    % complementarity is checked at the CURRENT iterate, so a QP touching a
    % future bound cannot certify a point that remains far from that bound.
    physicalLower=lower-x>=-trust;physicalUpper=upper-x<=trust;
    lowerDual=multipliers.lower(1:n).*physicalLower;
    upperDual=multipliers.upper(1:n).*physicalUpper;
    boundComplementarity=zeros(n,2);
    boundComplementarity(physicalLower,1)=abs(lowerDual(physicalLower).* ...
        (x(physicalLower)-lower(physicalLower)));
    boundComplementarity(physicalUpper,2)=abs(upperDual(physicalUpper).* ...
        (upper(physicalUpper)-x(physicalUpper)));
    stationarity=lagrangian-lowerDual+upperDual;
    optimality=max([norm(stationarity,inf);abs(inequality.*c);boundComplementarity(:)]);
    if violation<=options.ConstraintTolerance && optimality>options.OptimalityTolerance && ...
            mod(iteration,10)==0 && options.MaximumSolveSeconds-toc(clock)>0
        % Certification must not depend on the search Hessian's conditioning.
        % Check a second set of multipliers from an identity-metric QP against
        % the CURRENT nonlinear residuals and the same real hardware bounds.
        certificateOptions=optimoptions(qpOptions,'MaxTime',options.MaximumSolveSeconds-toc(clock));
        [~,~,certificateFlag,~,certificateDual]=quadprog(blkdiag(speye(n),100), ...
            [g;penalty],A,b,Aeq,-eq,qpLower,qpUpper,[],certificateOptions);
        if certificateFlag>0
            certificateLower=certificateDual.lower(1:n).*physicalLower;
            certificateUpper=certificateDual.upper(1:n).*physicalUpper;
            certificateGradient=g+jc*certificateDual.ineqlin+je*certificateDual.eqlin- ...
                certificateLower+certificateUpper;
            certificateComplementarity=zeros(n,2);
            certificateComplementarity(physicalLower,1)=abs(certificateLower(physicalLower).* ...
                (x(physicalLower)-lower(physicalLower)));
            certificateComplementarity(physicalUpper,2)=abs(certificateUpper(physicalUpper).* ...
                (upper(physicalUpper)-x(physicalUpper)));
            certificateOptimality=max([norm(certificateGradient,inf); ...
                abs(certificateDual.ineqlin.*c);certificateComplementarity(:)]);
            optimality=min(optimality,certificateOptimality);
        end
    end
    values=struct('iteration',iteration,'fval',cost, ...
        'constrviolation',violation,'firstorderopt',optimality);
    state="iter";if iteration==0,state="init";end
    if ~isempty(options.OutputFcn) && options.OutputFcn(x,values,state)
        exitflag=-1;break;
    end
    if violation<=options.ConstraintTolerance && optimality<=options.OptimalityTolerance
        exitflag=1;break;
    end
    if iteration>=options.MaximumIterations,break;end
    meritWeight=max(10,1.5*max([inequality;abs(equality)]));
    delta=direction(1:n);baseError=sum(max(c,0))+sum(abs(eq));
    baseMerit=cost+meritWeight*baseError;
    linearError=sum(max(c+jc.'*delta,0))+sum(abs(eq+je.'*delta));
    prediction=-(g.'*delta)+meritWeight*(baseError-linearError);
    accepted=false;
    for search=0:10
        fraction=0.5^search;candidate=min(upper,max(lower,x+fraction*delta));
        trialCost=objective(candidate);[trialC,trialE]=constraints(candidate);calls=calls+1;
        if isfinite(trialCost) && all(isfinite([trialC;trialE])) && ...
                trialCost+meritWeight*(sum(max(trialC,0))+sum(abs(trialE)))<= ...
                    baseMerit-1e-4*fraction*max(prediction,0)
            step=candidate-x;stepSize=norm(step,inf);
            previous=struct('Step',step,'Inequality',inequality, ...
                'Equality',equality,'Gradient',lagrangian);
            x=candidate;accepted=true;
            if search==0,trust=min(1.0,1.25*trust);end
            break;
        end
    end
    if ~accepted
        trust=trust/2;previous=struct();
        if trust<1e-5,exitflag=-2;break;end
    end
end
[cost,~]=objective(x);[c,eq]=constraints(x);
violation=max([0;c;abs(eq);lower-x;x-upper]);
output=struct('iterations',iteration,'funcCount',calls,'constrviolation',violation, ...
    'stepsize',stepSize,'algorithm','sparse elastic SQP','firstorderopt',optimality, ...
    'message','Sparse SQP terminated; acceptance requires independent physical and KKT checks.', ...
    'wallclocktime',toc(clock));
if ~isempty(options.OutputFcn)
    values=struct('iteration',iteration,'fval',cost, ...
        'constrviolation',violation,'firstorderopt',optimality);
    options.OutputFcn(x,values,"done");
end
end

