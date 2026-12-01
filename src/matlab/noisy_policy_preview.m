function [corruptedP10,details] = noisy_policy_preview( ...
    idealP10,zr,noiseRatio,corruptionSeed,cfg)

arguments
    idealP10 double
    zr double
    noiseRatio (1,1) double {mustBeNonnegative}
    corruptionSeed (1,1) double
    cfg (1,1) struct
end
assert(size(idealP10,1)==numel(zr),'Preview and road lengths must match.');
zr = zr(:);
roadSigma = std(zr,0);
if roadSigma<=eps, roadSigma = max(rms(zr),cfg.previewScale_m/100); end
if noiseRatio==0
    corruptedP10 = idealP10;
    empiricalSigma = 0;
else
    stream = RandStream('mt19937ar','Seed',round(corruptionSeed));
    noise = noiseRatio*roadSigma*randn(stream,size(idealP10));
    relative = idealP10+noise-zr;
    limit = cfg.corruptionClipRatio*cfg.previewScale_m;
    relative = min(limit,max(-limit,relative));
    corruptedP10 = relative+zr;
    empiricalSigma = std(noise(:),0);
end
details = struct('Mode','GaussianNoiseOnly', ...
    'CorruptionSeed',corruptionSeed,'RoadSigma_m',roadSigma, ...
    'NoiseRatio',noiseRatio,'TargetNoiseSigma_m',noiseRatio*roadSigma, ...
    'EmpiricalNoiseSigma_m',empiricalSigma, ...
    'MaximumAbsoluteRelativePreview_m', ...
    max(abs(corruptedP10-zr),[],'all'));
end
