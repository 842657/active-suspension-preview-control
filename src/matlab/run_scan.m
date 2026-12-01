function s=run_scan(study,caseNumber,mode,pair,steps)
% Select the road and parameter level with SourceCase in conditions.csv.
arguments
    study (1,1) string {mustBeMember(study,["road_class","speed","sprung_mass","suspension_parameters","force_limit","force_rate","actuator_lag","preview_horizon","confidence_parameters"])}
    caseNumber (1,1) double
    mode (1,1) string {mustBeMember(mode,["COMPOSITE","PACKET"])}
    pair (1,1) double {mustBeMember(pair,[1 2 3])}
    steps (1,1) double = inf
end
[p,models,root]=load_study();base=root+"/data/scans/"+study;
lock=readtable(base+"/conditions.csv",TextType="string");
r=lock(lock.SourceCase==caseNumber & lock.Mode==mode,:);assert(height(r)==1);r=table2struct(r);
horizon=.5;if study=="preview_horizon",horizon=1;end
spec=struct('RoadSeed',r.PhysicalSeed,'Speed',r.Speed,'Grade',r.Grade,'BaseSeed',r.BaseSeed,'Duration',60,'Horizon',horizon);
if ~ismember(study,["road_class","preview_horizon","confidence_parameters"]),d=spatial_road(spec);
else
    if study=="preview_horizon",spec.RoadSeed=r.BaseSeed;end
    d=dense_road(spec,horizon);
end
if mode=="COMPOSITE"
    sched=jsondecode(fileread(root+"/config/event_schedule.json"));faults=jsondecode(fileread(root+"/config/fault_conditions.json"));
    r.Condition="COMPOSITE";
    raw=zeros(size(d.idealP50));valid=false(size(raw));
    for offset=0:50:size(raw,2)-1
        cols=offset+(1:50);stream=r;stream.MaskSeed=r.MaskSeed+1000*offset;stream.MissingSeed=r.MissingSeed+1000*offset;
        [raw(:,cols),valid(:,cols)]=composite_input(d.t,d.zr,d.idealP50(:,cols),stream,p,faults,sched,offset);
    end
else
    d.t=d.t(1:1601);d.zr=d.zr(1:1601);d.idealP50=d.idealP50(1:1601,:);d.dense=d.dense(1:1600*160+1);
    [raw,valid]=interrupt_packets(d.idealP50,str2double(split(string(r.PacketLengths_ms),"/")));
end
mapping=preview_mapping(r.Horizon,p.Ts);p.previewFullPointCount=mapping.FullPointCount;p.previewTime_s=r.Horizon;p.previewPolicyIndices=mapping.PolicyIndices;
cols=1:mapping.FullPointCount;d.idealP50=d.idealP50(:,cols);d.rawP50=raw(:,cols);d.transportValidity=valid(:,cols);
beta=.4;
if study=="confidence_parameters"
    coeff=readtable(base+"/coefficients.csv");z=coeff(coeff.SettingID==r.SettingID,:);
    beta=z.BetaT;p.confidenceBetaRealRatio=z.BetaR;p.confidenceLambdaReal=z.LambdaR;
end
[d,alpha]=receive_preview(d,p,beta);
factors=[1 1 1;.9 1 1;1.1 1 1;1 .8 1;1 1.2 1;1 1 .9;1 1 1.1];
q=factors(r.PlantCase,:);
act=struct('ms',p.ms*r.Mass,'mu',p.mu,'ks',p.ks*q(1),'cs',p.cs*q(2),'kt',p.kt*q(3),'limit',r.ForceLimit,'delta',r.DeltaForce,'tau',r.Tau);
W=repmat([0 0 0 1 1 0],numel(d.t),1);W(:,end)=alpha;
s=rollout_prefix(d,p,models,pair,["Passive","LQR","NonPreview","IdealPreview","UngatedPreview","Proposed"],W,act,min(steps,numel(d.t)-1));
end
