function [corruptedP50,validityMask,details] = ...
    noise_input(idealP50,zr,noiseRatio, ...
    corruptionSeed,cfg)

arguments
    idealP50 double
    zr double
    noiseRatio (1,1) double {mustBeNonnegative}
    corruptionSeed (1,1) double
    cfg (1,1) struct
end
zr = zr(:);
assert(size(idealP50,1)==numel(zr), ...
    'Preview and road lengths must match.');
assert(size(idealP50,2)==cfg.previewFullPointCount, ...
    'Preview width must equal cfg.previewFullPointCount.');
roadSigma = std(zr,0);
if roadSigma<=eps
    roadSigma = max(rms(zr),cfg.previewScale_m/100);
end
if noiseRatio==0
    corruptedP50 = idealP50;
    empiricalSigma = 0;
else
    stream = RandStream('mt19937ar','Seed',round(corruptionSeed)+500000);
    noise = noiseRatio*roadSigma*randn(stream,size(idealP50));
    corruptedP50 = idealP50+noise;
    empiricalSigma = std(noise(:),0);
end
validityMask = true(size(corruptedP50));

idealP10 = idealP50(:,cfg.previewPolicyIndices);
[anchoredP10,p10Details] = noisy_policy_preview( ...
    idealP10,zr,noiseRatio,corruptionSeed,cfg);
corruptedP50(:,cfg.previewPolicyIndices) = anchoredP10;
relative = corruptedP50-zr;
limit = cfg.corruptionClipRatio*cfg.previewScale_m;
relative = min(limit,max(-limit,relative));
corruptedP50 = relative+zr;

details = struct('Mode','GaussianNoiseOnly', ...
    'CorruptionSeed',corruptionSeed,'RoadSigma_m',roadSigma, ...
    'NoiseRatio',noiseRatio,'TargetNoiseSigma_m',noiseRatio*roadSigma, ...
    'EmpiricalP50NoiseSigma_m',empiricalSigma, ...
    'MaximumAbsoluteRelativePreview_m',max(abs(relative),[],'all'), ...
    'AnchoredToUngatedPreviewP10',true,'UngatedPreviewP10Details',p10Details);
end

