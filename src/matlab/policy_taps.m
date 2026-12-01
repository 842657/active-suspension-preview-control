function [causal,mask,source] = policy_taps(recovered,reliability,recoveryInfo,cfg)
% Correct only policy input points outside the recoverable range.
indices = reshape(cfg.previewPolicyIndices,1,[]);
[n,width] = size(recovered);
assert(width==cfg.previewFullPointCount && isequal(size(recovered),size(reliability)));
h = recoveryInfo.RecoverablePointCount(:);
delay = recoveryInfo.EstimatedDelaySamples(:);
locked = recoveryInfo.LockedMask(:);
assert(numel(h)==n && all(h+delay==width));
mask = locked & (h<indices);
causal = recovered(:,indices);
source = zeros(n,1);
for k=find(any(mask,2)).'
    assert(~any(reliability(k,h(k)+1:end)));
    assert(all(recovered(k,h(k)+1:end)==recovered(k,h(k))));
    j = 1:h(k);
    raw = j+delay(k);
    assert(isequal(reliability(k,j),recoveryInfo.PreAlignmentReliability(k,raw)));
    supported = reliability(k,j) & recoveryInfo.SupportCount(k,raw)>=cfg.unifiedRecoveryMinimumSupport ...
        & ~recoveryInfo.CurrentOutlierFlag(k,raw);
    latest = find(supported,1,'last');
    if isempty(latest), continue, end
    source(k) = latest;
    causal(k,mask(k,:)) = recovered(k,latest);
end
original = recovered(:,indices);
assert(isequal(causal(~mask),original(~mask)) && all(isfinite(causal),'all'));
end
