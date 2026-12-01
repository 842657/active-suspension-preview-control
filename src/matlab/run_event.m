function s=run_event(road,mode,pair,steps,family)
% steps is the number of control intervals. Omit it to run the full road.
arguments
    road (1,1) string
    mode (1,1) string
    pair (1,1) double {mustBeMember(pair,[1,2,3])}
    steps (1,1) double = inf
    family (1,1) string {mustBeMember(family,["main","ablation"])} = "main"
end
[p,models,root]=load_study();
d=event_input(road,mode,p,root);
[d,alpha]=receive_preview(d,p,.4);
if family=="main"
    arms=["Passive","LQR","NonPreview","IdealPreview","UngatedPreview","Proposed"];
    W=repmat([0 0 0 1 1 0],numel(d.t),1);W(:,end)=alpha;
else
    arms=["UngatedPreview","RawEqual","RawScalar","RawGate","GuardNP","GuardEqual","GuardOpen","ProposedT","ProposedR","ProposedV","ProposedTR","ProposedTV","ProposedRV","Proposed"];
    ref=confidence_components(d.rawP50,d.transportValidity,d.zr,p);d.rawScore=ref.c;
    cfg=jsondecode(fileread(root+"/config/raw_gate.json"));
    weights=raw_input_weight(ref.c,cfg);n=numel(alpha);
    W=[ones(n,1),.5*ones(n,1),ones(n,1),weights,zeros(n,1),.5*ones(n,1),ones(n,1),zeros(n,7)];
    comps=["T","R","V","TR","TV","RV","TRV"];
    for j=1:7,W(:,7+j)=confidence_weight(d,p,comps(j),.4);end
end
act=struct('ms',p.ms,'mu',p.mu,'ks',p.ks,'cs',p.cs,'kt',p.kt,'limit',p.Fmax,'delta',inf,'tau',0);
n=min(steps,numel(d.t)-1);assert(n>=1 && n==floor(n));
s=rollout_prefix(d,p,models,pair,arms,W,act,n);
end
