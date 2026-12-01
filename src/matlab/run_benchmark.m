function s=run_benchmark(study,caseNumber,pair,steps,variant)
arguments
    study (1,1) string {mustBeMember(study,["feedback","ideal_preview","noise","point_loss","delay","outliers","scale_drift"])}
    caseNumber (1,1) double
    pair (1,1) double {mustBeMember(pair,[1 2 3])}
    steps (1,1) double = inf
    variant (1,1) string {mustBeMember(variant,["standard","interpolation","random_age"])} = "standard"
end
[p,models,root]=load_study();base=root+"/data/benchmarks/"+study;
cases=readtable(base+"/conditions.csv",TextType="string");row=cases(cases.Case==caseNumber,:);assert(height(row)==1);r=table2struct(row);
d=dense_road(r,.5*double(study~="feedback"));ideal=d.idealP50;raw=ideal;valid=true(size(raw));
switch study
case "noise"
    cfg=jsondecode(fileread(root+"/config/noise.json"));p.corruptionClipRatio=cfg.corruptionClipRatio;
    [raw,valid]=noise_input(ideal,d.zr,r.Noise,r.FaultSeed,p);
case "point_loss"
    [raw,valid]=point_loss_input(ideal,d.zr,r.Dropout,r.FaultSeed,p);
case "delay"
    p.delaySamples=[0,2,5,10];[raw,valid]=delayed_input(ideal,d.zr,r.Delay,r.FaultSeed,p);
case "outliers"
    [raw,valid]=outlier_input(ideal,d.zr,r.OutlierRate,r.OutlierAmp,r.FaultSeed);
case "scale_drift"
    c=struct('ScaleFactor',r.Scale,'DriftStdRoadSigma',r.Drift,'DriftTimeConstant_s',r.DriftTau,'ConditionID',r.ConditionID,'ConditionLabel',r.Condition);
    [raw,valid]=scale_drift_input(ideal,d.zr,d.t,struct2table(c),r.FaultSeed,p);
end
valid=logical(valid);
switch variant
case "interpolation"
    assert(study=="point_loss");
    for k=find(~all(valid,2)).'
        pts=[0,find(valid(k,:))];v=[d.zr(k),raw(k,pts(2:end))];ix=find(~valid(k,:));
        if numel(pts)==1,raw(k,ix)=v(1);else,raw(k,ix)=interp1(pts,v,min(ix,pts(end)),'linear');end
    end
case "random_age"
    assert(study=="delay" && r.Delay==0);stream=RandStream('mt19937ar','Seed',r.FaultSeed);
    age=randi(stream,[0 10],numel(d.t),1);raw=ideal(max((1:numel(d.t))'-age,1),:);
end
d.rawP50=raw;d.transportValidity=valid;[d,alpha]=receive_preview(d,p,.4);
act=struct('ms',p.ms*r.Mass,'mu',p.mu,'ks',p.ks,'cs',p.cs,'kt',p.kt,'limit',r.ForceLimit,'delta',r.DeltaForce,'tau',r.Tau);
arms=["Passive","LQR","NonPreview","IdealPreview","UngatedPreview","Proposed"];W=repmat([0 0 0 1 1 0],numel(d.t),1);W(:,end)=alpha;
if study=="feedback",arms=arms(1:3);W=W(:,1:3);
elseif study=="ideal_preview",arms=["NonPreview","IdealPreview","IdealPreviewZero"];W=repmat([0 1 1],numel(d.t),1);end
s=rollout_prefix(d,p,models,pair,arms,W,act,min(steps,numel(d.t)-1));
end
