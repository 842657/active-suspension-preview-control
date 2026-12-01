function [s,request,alpha,rec,taps,guard]=online_tick(s,packet,valid,z,X,A,B,p,M)
k=s.k+1;s.k=k;delta=z-s.mean;s.mean=s.mean+delta/k;s.M2=s.M2+delta*(z-s.mean);
scale=max(sqrt(max(0,s.M2/max(1,k-1))),p.unifiedRecoveryMinimumScale_m);
D=p.delayEstimatorMaximumSamples;
if k>1
    for h=0:min(k-1,D)
        ix=1:h+1;use=s.preOk(ix);if nnz(use)<max(1,ceil(p.delayEstimatorMinimumUsableFraction*(h+1))),continue;end
        road=[flipud(s.z(1:h));z].';v=abs(s.pre(ix)-road);v=min(v(use),p.delayEstimatorResidualClipRatio*scale);
        s.sum(h+1)=s.sum(h+1)+sqrt(mean(v.^2));s.count(h+1)=s.count(h+1)+1;
    end
    ag=s.sum./max(1,s.count);ag(s.count<p.delayEstimatorMinimumScoreCount)=inf;
    [best,idx]=min(ag);candidate=idx-1;ordered=sort(ag);second=ordered(2);
    if candidate==s.lastCandidate,s.streak=s.streak+1;else,s.streak=1;s.lastCandidate=candidate;end
    exact=best<=p.delayEstimatorExactScoreTolerance_m && second-best>=p.delayEstimatorExactSeparationTolerance_m;
    ordinary=k>=p.delayEstimatorMinimumSampleCount && best<=p.delayEstimatorMaximumScoreRatio*scale && second-best>=p.delayEstimatorMinimumSeparationRatio*scale;
    ready=s.streak>=p.delayEstimatorLockSamples && (exact||ordinary);
    deadline=~s.locked && k>=round(p.delayEstimatorDecisionDeadline_s/p.Ts)+1 && all(isfinite(ag)) && scale>=p.delayEstimatorDeadlineMinimumExcitation_m;
    if ready||deadline
        if ~s.locked,s.locked=true;s.lag=candidate;
        elseif candidate~=s.lag && best+p.delayEstimatorRelockImprovementRatio*scale<ag(s.lag+1)
            if candidate==s.relock,s.relockCount=s.relockCount+1;else,s.relock=candidate;s.relockCount=1;end
            if s.relockCount>=p.delayEstimatorRelockSamples,s.lag=candidate;s.relockCount=0;s.relock=-1;end
        else,s.relockCount=0;s.relock=-1;end
    else,s.relockCount=0;s.relock=-1;end
else
    best=inf;second=inf;candidate=0;exact=false;
end
depth=p.unifiedRecoveryHistoryDepthSamples;F=nan(depth,50);v=packet;v(~valid)=nan;F(1,:)=v;
for h=1:min(depth-1,k-1)
    j=1:50-h;v=s.raw(h,j+h);v(~s.valid(h,j+h))=nan;F(h+1,j)=v;
end
cnt=sum(isfinite(F),1);pre=median(F,1,'omitnan');md=median(abs(F-pre),1,'omitnan');
out=abs(packet-pre)>p.unifiedRecoveryOutlierMADMultiplier*max(1.4826*md,p.unifiedRecoveryMinimumScale_m)&cnt>=3&valid;
pre(cnt==0)=packet(cnt==0);preOk=(valid&~out)|cnt>=p.unifiedRecoveryMinimumSupport;
support=preOk&~out&cnt>=p.unifiedRecoveryMinimumSupport;
num=50-s.lag;rec=pre;rel=false(1,50);if s.locked
    rec(1:num)=pre(1+s.lag:end);rel(1:num)=preOk(1+s.lag:end);rec(num+1:end)=rec(num);
end
idx=p.previewPolicyIndices;taps=rec(idx);
if s.locked && num<50
    supported=rel(1:num)&cnt(1+s.lag:end)>=p.unifiedRecoveryMinimumSupport&~out(1+s.lag:end);
    last=find(supported,1,'last');if ~isempty(last),taps(idx>num)=rec(last);end
end
if k==1,T=1;R=0;
else
    T=exp(-mean(abs(rec(1:49)-s.rec(1,2:50)))/(sqrt(mean(rec.^2))+p.confidenceEpsilon)/.4);
    err=abs(s.rec(1,1)-z);if k==2,s.eSmooth=err;else,s.eSmooth=p.confidenceLambdaReal*s.eSmooth+(1-p.confidenceLambdaReal)*err;end
    R=exp(-s.eSmooth/s.betaReal);
end
V=mean(rel);verified=rel;usable=all(valid)&all(preOk)&~any(out);tol=p.delayEstimatorExactScoreTolerance_m;
if ~s.locked
    two=k>1&&usable&&s.usable&&all(abs(packet(1:49)-s.raw(1,2:50))<=tol)&&all(abs(pre(1:49)-s.pre(2:50))<=tol)&&abs(s.raw(1,1)-z)<=tol&&abs(s.pre(1)-z)<=tol;
    if two||(usable&&isfinite(best)&&isfinite(second)&&candidate==0&&exact),verified=preOk;end
end
earned=verified;
if ~s.locked
    j=1:min(k-1,50);m=sub2ind([50,50],j,j);use=s.support(m);j=j(use);m=m(use);
    if ~isempty(j)
        gain=abs(s.z(j).'-z)-abs(reshape(s.rec(m),1,[])-z);
        s.earnedValue(j)=p.confidenceLambdaReal*s.earnedValue(j)+(1-p.confidenceLambdaReal)*gain;s.earnedCount(j)=s.earnedCount(j)+1;
    end
    mark=support&(1:50)>candidate&s.earnedCount>=p.delayEstimatorMinimumScoreCount&s.earnedValue>0;
    if isfinite(best)&&isfinite(second)&&any(mark(idx)),earned=earned|mark;end
end
v0=mean(verified);q=sqrt(T*R);j=[q,q*v0,q*mean(earned)];cap=smooth((T-.04)/.96);target=min(smooth((j-.04)/.51),cap);
for h=1:3
    en=s.gates(h,1);armed=s.gates(h,2);hi=s.gates(h,3);lo=s.gates(h,4);f=s.gates(h,5);
    if en
        if j(h)<=.04,lo=lo+1;else,lo=0;end
        if lo>=15,en=0;hi=0;lo=0;f=0;end
    else
        lo=0;if j(h)>=.08,hi=hi+1;else,hi=0;end
        required=50;if ~armed&&k<=200,required=1;end
        if hi>=required,en=1;armed=1;end
    end
    if en,f=.81*f+(1-.81)*target(h);end
    s.gates(h,:)=[en armed hi lo f];
end
upper=s.gates(1,5);alpha=s.gates(2,5);z0=target(2);zz=z0;
ok=s.locked&&v0>0&&zz>0&&alpha>0&&upper>0&&upper>=alpha;gap=max(0,target(1)-zz);limit=min(gap,zz);
dose=0;add=0;if ok
    if num==50,dose=(1-.81)*limit;add=-dose;
    else,add=min(gap,max(0,min(smooth((j(2)*50/num-.04)/.51),cap)-zz));end
end
[alpha,s.filter(1)]=bound(alpha,upper,ok,add,s.filter(1));zz=zz+add;
tilt=min(limit,dose*(R+R*(1-R)/.02));[alpha,s.filter(2)]=bound(alpha,upper,ok&&num==50,dose-tilt,s.filter(2));zz=zz+dose-tilt;
if ~s.locked,alpha=s.gates(3,5);zz=target(3);end
active=s.locked&&alpha>0;tight=cap-.1*cap*(1-cap);shrink=0;
if active&&R>=.99&&V==1&&zz>tight,shrink=tight-zz;end
extra=0;if active&&num==50,extra=min(max(0,zz+shrink),max(0,z0-min(smooth((V*q-.04)/.51),cap)));end
before=alpha;[alpha,s.filter(3)]=bound(alpha,1,active,shrink-extra,s.filter(3));
if active,s.filter(3)=alpha-before;end
for h=[1 4 8 12]
    if k<=h,continue;end
    if s.valid(h,h),pv=s.raw(h,h);else,pv=s.rec(h,h);end
    dv=pv-s.z(h);ob=z-s.z(h);if ob<min(.7*dv,1.5*dv)-.002||ob>max(.7*dv,1.5*dv)+.002,s.guardUntil=k+11;break;end
end
guard=k<=s.guardUntil;
if guard,s.cross=0;s.square=0;
elseif k>1&&s.valid(1,1),pr=s.raw(1,1)-s.z(1);s.cross=.97*s.cross+pr*(z-s.z(1));s.square=.97*s.square+pr^2;end
g=1;if k>=11&&s.square>1e-6,g=min(1.5,max(.7,(s.cross+1e-6)/(s.square+1e-6)));end
f=s.queue(1);ds=X(1)-X(3);vs=X(2)-X(4);acc=(f-p.ks*ds-p.cs*vs)/p.ms;
obs=[X(2);acc/10;ds/.15;vs/2;(X(3)-z)/.05;s.prior/p.Fmax];
pv=actor_action(A,min(5,max(-5,[obs;(taps(:)-z)/p.previewScale_m;1])));
np=actor_action(B,min(5,max(-5,obs)));nom=alpha*pv+(1-alpha)*np;
request=0;if ~guard
    rel12=rec(1:12).'-z;[u,yes]=constrained_force_mex(X,s.queue,z,rel12,g,g,0,nom,inf);
    if ~yes
        [xx,held,rr]=predict_queue(X,f,s.queue(2:3)/p.Fmax,3,3,[z;z+g*rel12],M,p);
        args={xx,held,rr,nom,M,.15,1000,1,.01};try,u=solve_force(args{:});catch err,if ~contains(err.message,'QP feasibility residual'),rethrow(err);end;u=retry_force(args{:});end
    end
    request=p.Fmax*u;
end
s.queue=[s.queue(2:3);request];s.prior=f;
s.z=[z;s.z(1:49)];s.raw=[packet;s.raw(1:49,:)];s.valid=[valid;s.valid(1:49,:)];
s.support=[support;s.support(1:49,:)];s.rec=[rec;s.rec(1:49,:)];s.pre=pre;s.preOk=preOk;s.usable=usable;
end
function y=smooth(x),x=max(0,min(1,x));y=x.*x.*(3-2*x);end
function [a,mem]=bound(a,upper,ok,delta,mem)
if ~ok,mem=0;return;end
mem=.81*mem+(1-.81)*delta;old=a;asked=a+mem;a=min(upper,max(0,asked));if a~=asked,mem=a-old;end
end
