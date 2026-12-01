function [corruptedP50,validityMask,details] = ...
    point_loss_input(idealP50,zr,dropoutRate,seed,cfg)

arguments
    idealP50 double
    zr double
    dropoutRate (1,1) double {mustBeGreaterThanOrEqual(dropoutRate,0), ...
        mustBeLessThanOrEqual(dropoutRate,1)}
    seed (1,1) double {mustBeInteger,mustBeNonnegative}
    cfg (1,1) struct
end

zr = zr(:);
[sampleCount,previewPointCount] = size(idealP50);
assert(sampleCount==numel(zr), ...
    'road and preview sample counts differ.');
assert(previewPointCount==cfg.previewFullPointCount, ...
    'Unexpected preview width.');
assert(all(isfinite(idealP50),'all') && all(isfinite(zr)), ...
    'dropout input contains a nonfinite value.');

stream = RandStream('mt19937ar','Seed',seed);
validityMask = rand(stream,sampleCount,previewPointCount)>=dropoutRate;
corruptedP50 = zeros(size(idealP50));
lastValid = repmat(zr(1),1,previewPointCount);
holdAge = zeros(1,previewPointCount);
maximumHoldAge = 0;
for k = 1:sampleCount
    valid = validityMask(k,:);
    missing = ~valid;
    lastValid(valid) = idealP50(k,valid);
    corruptedP50(k,valid) = idealP50(k,valid);
    corruptedP50(k,missing) = lastValid(missing);
    holdAge(valid) = 0;
    holdAge(missing) = holdAge(missing)+1;
    maximumHoldAge = max(maximumHoldAge,max(holdAge));
end

empiricalRate = mean(~validityMask,'all');
previewError = corruptedP50-idealP50;
zeroDropoutError = 0;
if dropoutRate==0
    zeroDropoutError = max(abs(previewError),[],'all');
end
details = struct( ...
    'RequestedDropoutRate',dropoutRate, ...
    'EmpiricalDropoutRate',empiricalRate, ...
    'DropoutRateAbsoluteError',abs(empiricalRate-dropoutRate), ...
    'ZeroDropoutMaximumError_m',zeroDropoutError, ...
    'PreviewErrorRMS_m',rms(previewError,'all'), ...
    'PreviewErrorMaximum_m',max(abs(previewError),[],'all'), ...
    'MaximumHoldAgeSamples',maximumHoldAge, ...
    'MaximumHoldAge_s',maximumHoldAge*cfg.Ts, ...
    'HandlingMethod','CAUSAL_POINTWISE_HOLD_LAST_VALID', ...
    'RandomProcess','IID_BERNOULLI_POINT_DROPOUT', ...
    'CorruptionSeed',seed);
assert(all(isfinite(corruptedP50),'all'), ...
    'dropout output contains a nonfinite value.');
if dropoutRate==0
    assert(isequal(corruptedP50,idealP50) && all(validityMask,'all'), ...
        'zero-dropout identity is not exact.');
end
end
