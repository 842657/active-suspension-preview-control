function [u,log]=retry_force(x,held,road,nominal,M,margin,rho,strategy,bodyWeight)
if nargin<9, bodyWeight=0; end
v=M.N-1; m=2*M.N-2; X=x;
load0=zeros(2*M.N,1); stroke0=load0; acc0=load0;
for k=1:2*M.N
    interval=ceil(k/2); start=road(interval)+(mod(k-1,2)/2)*(road(interval+1)-road(interval));
    slope=(road(interval+1)-road(interval))/M.Ts;
    f=0; if interval==1, f=held; end
    X=M.A*X+M.Bf*f+M.Bz*start+M.Bv*slope;
    zr=road(interval)+(mod(k-1,2)+1)/2*(road(interval+1)-road(interval));
    load0(k)=(M.F0-M.kt*(X(3)-zr))/M.F0;
    stroke0(k)=(X(1)-X(3))/.15;
    acc0(k)=M.AccelerationRow*X+f/M.ms;
end
b=[load0(3:end)-margin;M.StrokeTarget-stroke0(3:end);M.StrokeTarget+stroke0(3:end)];
linear=-2*nominal*ones(v,1);
controlH=M.HardH+2*bodyWeight*(M.AccelerationSensitivity.'*M.AccelerationSensitivity);
linear=linear+2*bodyWeight*M.AccelerationSensitivity.'*acc0(3:end);
log=struct('Plan',zeros(13,1),'LambdaIneq',zeros(66,1),'LambdaLower',zeros(13,1),...
    'LambdaUpper',zeros(13,1),'SoftUsed',false,'HardFlag',1,'ExitFlag',1,'QPSolved',false,...
    'MinHeldLoad',min(load0(1:2))*M.F0,'LoadSlack',0,'StrokeSlack',0);
plan=nominal*ones(v,1); H=controlH; AA=M.HardA; ff=linear;
if bodyWeight>0, plan=-H\ff; end
lb=-ones(v,1); ub=ones(v,1);
lambda=struct('ineqlin',zeros(3*m,1),'lower',zeros(v,1),'upper',zeros(v,1));
if strategy==1 && all(AA*plan<=b+1e-10) && all(abs(plan)<=1)
elseif strategy==1
    log.QPSolved=true;
    [plan,~,flag,~,lambda]=quadprog(H,ff,AA,b,[],[],lb,ub,[],M.Options);
    log.HardFlag=flag; log.ExitFlag=flag;
else
    log.HardFlag=0; log.ExitFlag=0;
end
if strategy==2 || log.ExitFlag<=0
    log.SoftUsed=true; log.QPSolved=true;
    H=blkdiag(controlH,2*rho,2e5); ff=[linear;0;0]; AA=M.SoftA;
    lb=[-ones(v,1);0;0]; ub=[ones(v,1);Inf;Inf];
    [plan,~,flag,~,lambda]=quadprog(H,ff,AA,b,[],[],lb,ub,[],M.Options);
    if flag<=0
        % Restart the solver with a feasible slack value.
        seed=[zeros(v,1);max(0,-min(b(1:m)))+1e-6;max(0,-min(b(m+1:end)))+1e-6];
        retry=optimoptions('quadprog','Display','off','Algorithm','active-set',...
            'ConstraintTolerance',1e-8,'OptimalityTolerance',1e-8,'MaxIterations',500);
        firstFlag=flag;
        [plan,~,flag,~,lambda]=quadprog(H,ff,AA,b,[],[],lb,ub,seed,retry);
        fprintf('QP_SOFT_RETRY initial=%d retry=%d rho=%g body=%g\n',firstFlag,flag,rho,bodyWeight);
    end
    log.ExitFlag=flag;
    assert(flag>0 && all(isfinite(plan)),'Soft QP failed, flag=%d',flag);
    log.LoadSlack=plan(end-1); log.StrokeSlack=plan(end);
end
residual=max([0;AA*plan-b;lb-plan;plan-ub]);
if residual>=2e-6
    retry=optimoptions('quadprog','Display','off','Algorithm','active-set','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10,'MaxIterations',1000);
    seed=plan;
    if log.SoftUsed, seed=[zeros(v,1);max(0,-min(b(1:m)))+1e-6;max(0,-min(b(m+1:end)))+1e-6];end
    [plan,~,log.ExitFlag,~,lambda]=quadprog(H,ff,AA,b,[],[],lb,ub,seed,retry);
    residual=max([0;AA*plan-b;lb-plan;plan-ub]);
    if log.SoftUsed,log.LoadSlack=plan(end-1);log.StrokeSlack=plan(end);end
end
assert(residual<2e-6 && log.ExitFlag>0,'QP feasibility residual %.4g',residual);
station=H*plan+ff+AA.'*lambda.ineqlin-lambda.lower+lambda.upper;
log.KKTResidual=max(abs(station));
log.Residual=residual; log.Plan(1:numel(plan))=plan;
log.LambdaIneq(1:3*m)=lambda.ineqlin; log.LambdaLower(1:numel(plan))=lambda.lower;
log.LambdaUpper(1:numel(plan))=lambda.upper;
chosen=plan(1:v);
log.MinControlledLoad=min(load0(3:end)+M.LoadSensitivity*chosen)*M.F0;
log.PeakPredictedStroke=max(abs(stroke0(3:end)+M.StrokeSensitivity*chosen))*.15;
u=min(1,max(-1,chosen(1)));
end
