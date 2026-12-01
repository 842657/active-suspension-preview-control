function [a,score,components]=confidence_weight(d,p,composition,betaT)

if nargin<3,composition="TRV";end
if nargin<4,betaT=.4;end
rec=d.recovery; raw=d.rawP50; valid=logical(d.transportValidity); reliable=logical(d.reliability);
pre=logical(rec.PreAlignmentReliability); outlier=logical(rec.CurrentOutlierFlag);
locked=logical(rec.LockedMask(:)); depth=rec.RecoverablePointCount(:);
assert(all(depth>=0)); [n,width]=size(raw);
zroad=d.zr(:); before=rec.RecoveredBeforeAlignmentP50;
tol=p.delayEstimatorExactScoreTolerance_m;best=rec.BestDelayScore_m(:);second=rec.SecondDelayScore_m(:);
finite=isfinite(best)&isfinite(second);sep=second-best>=p.delayEstimatorExactSeparationTolerance_m;
usable=all(valid,2)&all(pre,2)&~any(outlier,2);
exact=~locked&usable&finite&rec.CandidateDelaySamples(:)==0&best<=tol&sep;
over=all(abs(raw(2:end,1:end-1)-raw(1:end-1,2:end))<=tol,2)&all(abs(before(2:end,1:end-1)-before(1:end-1,2:end))<=tol,2)&abs(raw(1:end-1,1)-zroad(2:end))<=tol&abs(before(1:end-1,1)-zroad(2:end))<=tol;
exact=exact|(~locked&[false;usable(2:end)&usable(1:end-1)&over]);
verified=reliable;verified(exact,:)=pre(exact,:);
earned=verified;support=pre&~outlier&rec.SupportCount>=p.unifiedRecoveryMinimumSupport;
history=zeros(1,width);memory=history;lamR=p.confidenceLambdaReal;
for k=find(~locked).'
    cols=1:min(k-1,width);stamps=k-cols;
    lin=sub2ind([n,width],stamps,cols);ok=support(lin);
    j=cols(ok);h=stamps(ok);lin=lin(ok);
    if ~isempty(j)
        gain=abs(reshape(zroad(h),1,[])-zroad(k))-abs(reshape(d.recoveredP50(lin),1,[])-zroad(k));
        memory(j)=lamR*memory(j)+(1-lamR)*gain;history(j)=history(j)+1;
    end
    if finite(k)
        mark=support(k,:)&(1:width)>rec.CandidateDelaySamples(k)&history>=p.delayEstimatorMinimumScoreCount&memory>0;
        if any(mark(p.previewPolicyIndices)),earned(k,:)=earned(k,:)|mark;end
    end
end
t=exp(-d.confidence.TemporalError(:)/betaT);r=d.confidence.cReal(:);v=d.confidence.cValid(:);
components=[t,r,v];
valid0=mean(verified,2);start=mean(earned,2);
if ~contains(composition,"T"),t(:)=1;end
if ~contains(composition,"R"),r(:)=1;end
if ~contains(composition,"V"),v(:)=1;end
score=t.*r.*v;
neutral=sqrt(t.*r);cap=smoothstep((t-.04)/.96);bound=@(q) min(smoothstep((q-.04)/.51),cap);
upperZ=bound(neutral);upperA=nominal(neutral,upperZ);
if contains(composition,"V")
    q=valid0.*neutral;z=bound(q);z0=z;a=nominal(q,z);
    enabled=locked&valid0>0&z>0&a>0&upperA>0&upperA>=a;
    gap=max(0,upperZ-z);full=depth==width;limit=min(gap,z);dose=.19*(enabled&full).*limit;
    delta=-dose;ix=enabled&~full&depth>0;scaled=bound(q.*(width./max(1,depth)));
    delta(ix)=min(gap(ix),max(0,scaled(ix)-z(ix)));
    a=bounded(a,upperA,enabled,delta);z=z+delta;
    if contains(composition,"R")
        tilted=min(limit,dose.*(r+r.*(1-r)/.02));
        a=bounded(a,upperA,enabled&full,dose-tilted);z=z+dose-tilted;
    end
    if any(start~=valid0)
        q=start.*neutral;az=bound(q);alt=nominal(q,az);a(~locked)=alt(~locked);z(~locked)=az(~locked);
    end
else
    a=upperA;z=upperZ;
end
active=locked&a>0;tight=cap-.1*cap.*(1-cap);
ok=active&r>=.99&v==1&z>tight;shrink=zeros(n,1);shrink(ok)=tight(ok)-z(ok);
extra=zeros(n,1);
if contains(composition,"V")
    ok=active&full;warp=bound(v.*neutral);
    extra(ok)=min(max(0,z(ok)+shrink(ok)),max(0,z0(ok)-warp(ok)));
end
delta=shrink-extra;state=0;
for k=1:n
    if ~active(k),state=0;continue;end
    state=.81*state+(1-.81)*delta(k);prev=a(k);a(k)=min(1,max(0,prev+state));state=a(k)-prev;
end
end
function y=smoothstep(x)
x=max(0,min(1,x));y=x.*x.*(3-2*x);
end
function a=nominal(q,z)
a=zeros(size(q));state=0;high=0;low=0;enabled=false;armed=false;
for k=1:numel(q)
    if enabled
        if q(k)<=.04,low=low+1;else,low=0;end
        if low>=15,enabled=false;high=0;low=0;state=0;end
    else
        low=0;if q(k)>=.08,high=high+1;else,high=0;end
        required=50;if ~armed&&k<=200,required=1;end
        if high>=required,enabled=true;armed=true;end
    end
    if enabled,state=.81*state+(1-.81)*z(k);end
    a(k)=state;
end
end
function a=bounded(a,upper,guard,delta)
mem=0;
for k=1:numel(a)
    if ~guard(k),mem=0;continue;end
    mem=.81*mem+(1-.81)*delta(k);base=a(k);requested=base+mem;
    a(k)=min(upper(k),max(0,requested));
    if a(k)~=requested,mem=a(k)-base;end
end
end
