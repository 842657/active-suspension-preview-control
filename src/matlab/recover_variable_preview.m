function [alignedPreview,controllerReliability,recoveryInfo] = ...
    recover_variable_preview(rawPreview,transportValidity,zr,t,cfg)

% Use only current and past packets and observed road height at the wheel.
arguments
    rawPreview (:,:) double
    transportValidity (:,:) logical
    zr (:,1) double
    t (:,1) double
    cfg (1,1) struct
end
[sampleCount,pointCount] = size(rawPreview);
assert(isequal(size(rawPreview),size(transportValidity)) && ...
    sampleCount==numel(zr) && sampleCount==numel(t), ...
    'recovery input dimensions differ.');
assert(pointCount==cfg.previewFullPointCount && pointCount>=10, ...
    'recovery width differs from the active physical horizon.');

historyDepth = cfg.unifiedRecoveryHistoryDepthSamples;
minimumSupport = cfg.unifiedRecoveryMinimumSupport;
recovered = rawPreview;
reliability = false(size(transportValidity));
supportCount = zeros(size(rawPreview));
currentOutlierFlag = false(size(transportValidity));
repairedDropoutFlag = false(size(transportValidity));

for k = 1:sampleCount
    for j = 1:pointCount
        maximumLag = min([historyDepth-1,k-1,pointCount-j]);
        values = zeros(maximumLag+1,1);
        validValues = false(maximumLag+1,1);
        for q = 0:maximumLag
            values(q+1) = rawPreview(k-q,j+q);
            validValues(q+1) = transportValidity(k-q,j+q);
        end
        values = values(validValues);
        supportCount(k,j) = numel(values);
        if isempty(values)
            continue;
        end
        center = median(values);
        recovered(k,j) = center;
        madValue = median(abs(values-center));
        robustScale = max(1.4826*madValue,cfg.unifiedRecoveryMinimumScale_m);
        threshold = cfg.unifiedRecoveryOutlierMADMultiplier*robustScale;
        if transportValidity(k,j)
            currentOutlierFlag(k,j) = ...
                abs(rawPreview(k,j)-center)>threshold && numel(values)>=3;
        else
            repairedDropoutFlag(k,j) = numel(values)>=minimumSupport;
        end
        reliability(k,j) = transportValidity(k,j) || numel(values)>=minimumSupport;
        if currentOutlierFlag(k,j)
            reliability(k,j) = numel(values)>=minimumSupport;
        end
    end
end

maxDelay = min(cfg.delayEstimatorMaximumSamples,pointCount);
scoreSum = zeros(1,maxDelay+1);
scoreCount = zeros(1,maxDelay+1);
candidateHistory = zeros(sampleCount,1);
estimatedDelay = zeros(sampleCount,1);
bestScore = Inf(sampleCount,1);
secondScore = Inf(sampleCount,1);
lockedMask = false(sampleCount,1);
lockedDelay = 0; hasLock = false; firstLockSample = 0;
relockCount = 0; deadlineLockUsed = false;
previousCandidate = -1; stableCount = 0;
previousRelockCandidate = -1; relockStableCount = 0;

for k = 2:sampleCount
    currentScores = NaN(1,maxDelay+1);
    for candidate = 0:maxDelay
        if k-candidate<1
            continue;
        end
        evidenceCount = min(candidate+1,pointCount);
        pointIndices = 1:evidenceCount;
        roadIndices = (k-candidate):(k-candidate+evidenceCount-1);
        usable = reliability(k-1,pointIndices);
        required = max(1,ceil(cfg.delayEstimatorMinimumUsableFraction*evidenceCount));
        if nnz(usable)>=required
            residuals = abs(recovered(k-1,pointIndices(usable))- ...
                zr(roadIndices(usable)).');
            realizedScale = max(std(zr(1:k),0),cfg.unifiedRecoveryMinimumScale_m);
            residualClip = cfg.delayEstimatorResidualClipRatio*realizedScale;
            currentScores(candidate+1) = sqrt(mean(min(residuals,residualClip).^2));
        end
    end
    finiteCurrent = isfinite(currentScores);
    scoreSum(finiteCurrent) = scoreSum(finiteCurrent)+currentScores(finiteCurrent);
    scoreCount(finiteCurrent) = scoreCount(finiteCurrent)+1;
    aggregate = Inf(1,maxDelay+1);
    eligible = scoreCount>=cfg.delayEstimatorMinimumScoreCount;
    aggregate(eligible) = scoreSum(eligible)./scoreCount(eligible);
    [best,bestIndex] = min(aggregate);
    ordered = sort(aggregate);
    second = ordered(min(2,numel(ordered)));
    candidate = bestIndex-1;
    if candidate==previousCandidate
        stableCount = stableCount+1;
    else
        stableCount = 1; previousCandidate = candidate;
    end
    realizedScale = max(std(zr(1:k),0),cfg.unifiedRecoveryMinimumScale_m);
    exactEvidence = best<=cfg.delayEstimatorExactScoreTolerance_m && ...
        second-best>=cfg.delayEstimatorExactSeparationTolerance_m;
    ordinaryEvidence = k>=cfg.delayEstimatorMinimumSampleCount && ...
        best<=cfg.delayEstimatorMaximumScoreRatio*realizedScale && ...
        second-best>=cfg.delayEstimatorMinimumSeparationRatio*realizedScale;
    ready = stableCount>=cfg.delayEstimatorLockSamples && ...
        (exactEvidence || ordinaryEvidence);
    deadlineSample = round(cfg.delayEstimatorDecisionDeadline_s/cfg.Ts)+1;
    deadlineEvidence = ~hasLock && k>=deadlineSample && isfinite(best) && ...
        all(isfinite(aggregate)) && ...
        realizedScale>=cfg.delayEstimatorDeadlineMinimumExcitation_m;
    if ready || deadlineEvidence
        if ~hasLock
            lockedDelay = candidate; hasLock = true; firstLockSample = k;
            deadlineLockUsed = deadlineEvidence && ~ready;
        elseif candidate~=lockedDelay
            lockedScore = aggregate(lockedDelay+1);
            requiredImprovement = cfg.delayEstimatorRelockImprovementRatio*realizedScale;
            if best+requiredImprovement<lockedScore
                if candidate==previousRelockCandidate
                    relockStableCount = relockStableCount+1;
                else
                    previousRelockCandidate = candidate; relockStableCount = 1;
                end
                if relockStableCount>=cfg.delayEstimatorRelockSamples
                    lockedDelay = candidate; relockCount = relockCount+1;
                    previousRelockCandidate = -1; relockStableCount = 0;
                end
            else
                previousRelockCandidate = -1; relockStableCount = 0;
            end
        else
            previousRelockCandidate = -1; relockStableCount = 0;
        end
    end
    candidateHistory(k) = candidate;
    estimatedDelay(k) = lockedDelay;
    bestScore(k) = best; secondScore(k) = second; lockedMask(k) = hasLock;
end

alignedPreview = recovered;
controllerReliability = false(size(transportValidity));
recoverablePointCount = pointCount*ones(sampleCount,1);
for k = 1:sampleCount
    if ~lockedMask(k)
        continue;
    end
    delayUsed = estimatedDelay(k);
    recoverable = max(0,pointCount-delayUsed);
    recoverablePointCount(k) = recoverable;
    if recoverable>0
        alignedPreview(k,1:recoverable) = recovered(k,(1:recoverable)+delayUsed);
        controllerReliability(k,1:recoverable) = ...
            reliability(k,(1:recoverable)+delayUsed);
        if recoverable<pointCount
            alignedPreview(k,recoverable+1:end) = alignedPreview(k,recoverable);
        end
    else
        alignedPreview(k,:) = recovered(k,end);
    end
end

assert(all(isfinite(alignedPreview),'all'), ...
    'recovery produced a nonfinite preview.');
if firstLockSample==0, lockTime=Inf; else, lockTime=t(firstLockSample); end
recoveryInfo = struct('Method','CAUSAL_VARIABLE_HORIZON_BOUNDARY', ...
    'PhysicalPreviewPointCount',pointCount, ...
    'RecoveredBeforeAlignment',recovered,'PreAlignmentReliability',reliability, ...
    'SupportCount',supportCount,'CurrentOutlierFlag',currentOutlierFlag, ...
    'RepairedDropoutFlag',repairedDropoutFlag, ...
    'CandidateDelaySamples',candidateHistory, ...
    'EstimatedDelaySamples',estimatedDelay,'BestDelayScore_m',bestScore, ...
    'SecondDelayScore_m',secondScore,'LockedMask',lockedMask, ...
    'LockSample',firstLockSample,'LockTime_s',lockTime, ...
    'RelockCount',relockCount,'DeadlineLockUsed',deadlineLockUsed, ...
    'RecoverablePointCount',recoverablePointCount, ...
    'ZeroRecoverablePrefixMask',recoverablePointCount==0, ...
    'NoOracleControllerInputs',true,'UsesOnlyCurrentAndPastPackets',true, ...
    'UsesOnlyRealizedRoadHistory',true);
end
