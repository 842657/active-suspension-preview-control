function [rawP50,validity,faultMask,analysisMask,details]= ...
    drift_input(idealP50,zr,t,condition,seed,cfg)
arguments
    idealP50 double
    zr (:,1) double
    t (:,1) double
    condition (1,1) struct
    seed (1,1) double
    cfg (1,1) struct
end
assert(size(idealP50,1)==numel(t) && numel(zr)==numel(t), ...
    'preview dimensions differ.');
rawP50=idealP50; validity=ones(size(idealP50));
faultMask=false(size(idealP50)); drift=zeros(numel(t),1);
family=string(condition.FaultFamily); analysisMask=t>=cfg.analysisStart_s;
assert(family=="DRIFT");
        old=rng; cleanup=onCleanup(@()rng(old)); rng(seed,'twister');
        roadSigma=max(std(zr,0),1e-8);
        rho=exp(-cfg.Ts/condition.DriftTau_s);
        innovation=condition.DriftStdRatio*roadSigma*sqrt(1-rho^2);
        startIndex=find(t>=condition.FaultStart_s,1,'first');
        for k=max(2,startIndex):numel(t)
            drift(k)=rho*drift(k-1)+innovation*randn;
        end
        rawP50=idealP50+drift;
        faultMask=repmat(abs(drift)>0,1,size(idealP50,2));
        analysisMask=t>=condition.FaultStart_s;
        clear cleanup
assert(any(analysisMask),'fault-analysis window is empty.');
details=struct('ConditionCode',string(condition.ConditionCode), ...
    'FaultFamily',family,'Seed',seed,'Drift_m',drift, ...
    'FaultFraction',mean(faultMask(:)), ...
    'ValidityFraction',mean(validity(:)), ...
    'AnalysisFraction',mean(analysisMask));
end
