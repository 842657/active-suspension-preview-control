function s=closed_loop(d,p,models,pair,arms,W,actual,sub)
% Each controller advances its own vehicle, actuator, and delay queue.
if nargin<8,sub=80;end
M=prediction_model(p,12);M.StrokeTarget=.8;
K=[actual.ms,actual.mu,actual.ks,actual.cs,actual.kt,(actual.ms+actual.mu)*9.81];
lqr=[-5022.9357610206762 1320.5618172088102 7099.0326545260305 340.18137084227459];
n=numel(d.t);m=numel(arms);X=zeros(4,m);Q=zeros(3,m);prior=zeros(1,m);held=zeros(1,m);
s=struct('arms',arms,'pair',pair,'K',K,'t',d.t,'sub',sub,'actual',actual,'alpha',W,'retry',0);
s.force=zeros(n,m);s.request=s.force;s.queueOut=s.force;s.acc=s.force;s.ds=s.force;s.loadN=s.force;
s.log=zeros(n-1,12,m);s.guard=false(n,1);
ideal=startsWith(arms,"IdealPreview");pv=~ismember(arms,["Passive","LQR","NonPreview"])&~ideal;np=arms=="NonPreview"|arms=="RawEqual"|arms=="RawGate"|startsWith(arms,"Guard")|startsWith(arms,"Proposed");
protected=startsWith(arms,"Proposed")|startsWith(arms,"Guard");
rawT=(d.rawP50(:,p.previewPolicyIndices)-d.zr)/p.previewScale_m;
idealT=(d.idealP50(:,p.previewPolicyIndices)-d.zr)/p.previewScale_m;
recT=(d.taps-d.zr)/p.previewScale_m;until=0;cross=0;square=0;
for k=1:n
    z=d.zr(k);q=Q(1,:);s.queueOut(k,:)=q;
    if actual.tau>0,held=exp(-p.Ts/actual.tau)*held+(1-exp(-p.Ts/actual.tau))*q;else,held=q;end
    f=min(actual.limit,max(-actual.limit,min(prior+actual.delta,max(prior-actual.delta,held))));
    ds=X(1,:)-X(3,:);vs=X(2,:)-X(4,:);acc=(f-actual.ks*ds-actual.cs*vs)/actual.ms;
    s.force(k,:)=f;s.acc(k,:)=acc;s.ds(k,:)=ds;s.loadN(k,:)=max(0,K(end)-actual.kt*(X(3,:)-z));
    obs=[X(2,:);acc/10;ds/.15;vs/2;(X(3,:)-z)/.05;prior/p.Fmax];
    U=zeros(1,m);A=U;B=U;
    if any(pv)
        loc=find(pv);taps=repmat(rawT(k,:).',1,numel(loc));taps(:,protected(loc))=repmat(recT(k,:).',1,nnz(protected(loc)));
        sc=ones(1,numel(loc));sc(arms(loc)=="RawScalar")=d.rawScore(k);
        A(loc)=actor_action(models{pair,1},clip([obs(:,loc);taps;sc]));
    end
    if any(np),B(np)=actor_action(models{pair,2},clip(obs(:,np)));end
    U(arms=="NonPreview")=B(arms=="NonPreview");
    if any(ideal)
        ids=find(ideal);it=repmat(idealT(k,:).',1,numel(ids));it(:,arms(ids)=="IdealPreviewZero")=0;
        U(ideal)=actor_action(models{pair,3},clip([obs(:,ids);it;ones(1,numel(ids))]));
    end
    U(pv)=W(k,pv).*A(pv)+(1-W(k,pv)).*B(pv);
    if any(arms=="LQR"),U(arms=="LQR")=-lqr*X(:,arms=="LQR")/p.Fmax;end
    for age=[1 4 8 12]
        if age>size(d.rawP50,2),continue;end
        h=k-age;if h<1,continue;end
        val=d.rawP50(h,age);if ~d.transportValidity(h,age),val=d.recoveredP50(h,age);end
        pred=val-d.zr(h);arrived=z-d.zr(h);
        if arrived<min(.7*pred,1.5*pred)-.002||arrived>max(.7*pred,1.5*pred)+.002,until=k+11;break;end
    end
    s.guard(k)=k<=until;gain=1;
    if s.guard(k),cross=0;square=0;
    elseif k>1 && d.transportValidity(k-1,1)
        v=d.rawP50(k-1,1)-d.zr(k-1);cross=.97*cross+v*(z-d.zr(k-1));square=.97*square+v^2;
    end
    if k>=11 && square>1e-6,gain=min(1.5,max(.7,(cross+1e-6)/(square+1e-6)));end
    rel=d.recoveredP50(k,min(1:12,size(d.recoveredP50,2))).'-z;
    for h=find(protected)
        nom=U(h);
        if s.guard(k),U(h)=0;continue;end
        [u,ok]=constrained_force_mex(X(:,h),Q(:,h),z,rel,gain,gain,0,nom,inf);
        if ~ok
            [xx,prev,rr]=predict_queue(X(:,h),f(h),Q(2:3,h)/p.Fmax,3,3,[z;z+gain*rel],M,p);
            args={xx,prev,rr,nom,M,.15,1000,1,.01};try,u=solve_force(args{:});catch err,if ~contains(err.message,'QP feasibility residual'),rethrow(err);end;u=retry_force(args{:});end
            s.retry=s.retry+1;
        end
        U(h)=u;
    end

    request=p.Fmax*U;idx=arms=="LQR";request(idx)=min(actual.limit,max(-actual.limit,request(idx)));
    s.request(k,:)=request;
    if k<n
        off=(k-1)*160+1;[X,met]=integrate_vehicle(X,f,d.dense(off:off+160),K,sub);s.log(k,:,:)=reshape(met,[1,12,m]);
    end
    prior=f;Q=[Q(2:3,:);request];
end
assert(isequal(s.queueOut(4:end,:),s.request(1:end-3,:)) && all(isfinite(s.log),'all') && max(abs(s.force),[],'all')<=actual.limit+1e-7);
end
function y=clip(x),y=min(5,max(-5,x));end
