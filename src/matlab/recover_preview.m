function [alignedP50,controllerReliability,recoveryInfo] = ...
    recover_preview(rawP50,transportValidity,zr,t,cfg)

% Use only current and past packets and observed road height at the wheel.

arguments
    rawP50 (:,:) double
    transportValidity (:,:) logical
    zr (:,1) double
    t (:,1) double
    cfg (1,1) struct
end
[sampleCount,pointCount] = size(rawP50);
assert(isequal(size(rawP50),size(transportValidity)) && ...
    sampleCount==numel(zr) && sampleCount==numel(t), ...
    'unified-recovery input dimensions differ.');
assert(pointCount==cfg.previewFullPointCount, ...
    'Unexpected preview width.');

historyDepth = cfg.unifiedRecoveryHistoryDepthSamples;
minimumSupport = cfg.unifiedRecoveryMinimumSupport;
recovered = rawP50;
reliability = false(size(transportValidity));
supportCount = zeros(size(rawP50));
currentOutlierFlag = false(size(transportValidity));
repairedDropoutFlag = false(size(transportValidity));

for k = 1:sampleCount
    for j = 1:pointCount
        maximumLag = min([historyDepth-1,k-1,pointCount-j]);
        values = zeros(maximumLag+1,1);
        validValues = false(maximumLag+1,1);
        for q = 0:maximumLag
            values(q+1) = rawP50(k-q,j+q);
            validValues(q+1) = transportValidity(k-q,j+q);
        end
        values = values(validValues);
        supportCount(k,j) = numel(values);
        if isempty(values)
            reliability(k,j) = false;
            continue;
        end
        center = median(values);
        recovered(k,j) = center;
        madValue = median(abs(values-center));
        robustScale = max(1.4826*madValue,cfg.unifiedRecoveryMinimumScale_m);
        threshold = cfg.unifiedRecoveryOutlierMADMultiplier*robustScale;
        if transportValidity(k,j)
            currentOutlierFlag(k,j) = ...
                abs(rawP50(k,j)-center)>threshold && numel(values)>=3;
        else
            repairedDropoutFlag(k,j) = numel(values)>=minimumSupport;
        end
        reliability(k,j) = transportValidity(k,j) || ...
            numel(values)>=minimumSupport;
        if currentOutlierFlag(k,j)
            reliability(k,j) = numel(values)>=minimumSupport;
        end
    end
end

maxDelay = cfg.delayEstimatorMaximumSamples;
scoreSum = zeros(1,maxDelay+1);
scoreCountByCandidate = zeros(1,maxDelay+1);
candidateHistory = zeros(sampleCount,1);
estimatedDelay = zeros(sampleCount,1);
bestScore = Inf(sampleCount,1);
secondScore = Inf(sampleCount,1);
stableCountHistory = zeros(sampleCount,1);
lockedMask = false(sampleCount,1);
lockedDelay = 0;
hasLock = false;
firstLockSample = 0;
relockCount = 0;
deadlineLockUsed = false;
previousCandidate = -1;
stableCount = 0;
previousRelockCandidate = -1;
relockStableCount = 0;
relockStableCountHistory = zeros(sampleCount,1);

for k = 2:sampleCount
    currentScores = NaN(1,maxDelay+1);
    for candidate = 0:maxDelay
        if k-candidate<1
            continue;
        end
        pointIndices = 1:(candidate+1);
        roadIndices = (k-candidate):k;
        usable = reliability(k-1,pointIndices);
        required = max(1,ceil(cfg.delayEstimatorMinimumUsableFraction* ...
            numel(pointIndices)));
        if nnz(usable)>=required
            residuals = abs(recovered(k-1,pointIndices(usable))- ...
                zr(roadIndices(usable)).');
            realizedScale = max(std(zr(1:k),0), ...
                cfg.unifiedRecoveryMinimumScale_m);
            residualClip = cfg.delayEstimatorResidualClipRatio*realizedScale;
            clippedResiduals = min(residuals,residualClip);
            currentScores(candidate+1) = sqrt(mean(clippedResiduals.^2));
        end
    end
    finiteCurrent = isfinite(currentScores);
    scoreSum(finiteCurrent) = scoreSum(finiteCurrent)+currentScores(finiteCurrent);
    scoreCountByCandidate(finiteCurrent) = ...
        scoreCountByCandidate(finiteCurrent)+1;
    aggregate = Inf(1,maxDelay+1);
    for candidate = 0:maxDelay
        if scoreCountByCandidate(candidate+1)>= ...
                cfg.delayEstimatorMinimumScoreCount
            aggregate(candidate+1) = scoreSum(candidate+1)/ ...
                scoreCountByCandidate(candidate+1);
        end
    end
    [best,bestIndex] = min(aggregate);
    ordered = sort(aggregate);
    second = ordered(min(2,numel(ordered)));
    candidate = bestIndex-1;
    if candidate==previousCandidate
        stableCount = stableCount+1;
    else
        stableCount = 1;
        previousCandidate = candidate;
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
            lockedDelay = candidate;
            hasLock = true;
            firstLockSample = k;
            deadlineLockUsed = deadlineEvidence && ~ready;
        elseif candidate~=lockedDelay
            lockedScore = aggregate(lockedDelay+1);
            requiredImprovement = cfg.delayEstimatorRelockImprovementRatio* ...
                realizedScale;
            if best+requiredImprovement<lockedScore
                if candidate==previousRelockCandidate
                    relockStableCount = relockStableCount+1;
                else
                    previousRelockCandidate = candidate;
                    relockStableCount = 1;
                end
                if relockStableCount>=cfg.delayEstimatorRelockSamples
                    lockedDelay = candidate;
                    relockCount = relockCount+1;
                    previousRelockCandidate = -1;
                    relockStableCount = 0;
                end
            else
                previousRelockCandidate = -1;
                relockStableCount = 0;
            end
        else
            previousRelockCandidate = -1;
            relockStableCount = 0;
        end
    end
    candidateHistory(k) = candidate;
    estimatedDelay(k) = lockedDelay;
    bestScore(k) = best;
    secondScore(k) = second;
    stableCountHistory(k) = stableCount;
    relockStableCountHistory(k) = relockStableCount;
    lockedMask(k) = hasLock;
end

alignedP50 = recovered;
controllerReliability = false(size(transportValidity));
recoverablePointCount = pointCount*ones(sampleCount,1);
for k = 1:sampleCount
    if ~lockedMask(k)
        controllerReliability(k,:) = false;
        continue;
    end
    delayUsed = estimatedDelay(k);
    recoverable = pointCount-delayUsed;
    recoverablePointCount(k) = recoverable;
    alignedP50(k,1:recoverable) = recovered(k,(1:recoverable)+delayUsed);
    controllerReliability(k,1:recoverable) = ...
        reliability(k,(1:recoverable)+delayUsed);
    if recoverable<pointCount
        alignedP50(k,recoverable+1:end) = alignedP50(k,recoverable);
        controllerReliability(k,recoverable+1:end) = false;
    end
end

assert(all(isfinite(alignedP50),'all'), ...
    'unified recovery produced a nonfinite preview.');
lockSample = firstLockSample;
if lockSample==0, lockTime = Inf; else, lockTime=t(lockSample); end
recoveryInfo = struct( ...
    'Method',['CAUSAL_DIAGONAL_MEDIAN_PLUS_CUMULATIVE_CLIPPED_RMS_' ...
    'ROAD_HISTORY_DELAY_ALIGNMENT_WITH_BOUNDED_DECISION_AND_' ...
    'HYSTERETIC_EVIDENCE_RELOCK'], ...
    'RecoveredBeforeAlignmentP50',recovered, ...
    'PreAlignmentReliability',reliability, ...
    'SupportCount',supportCount, ...
    'CurrentOutlierFlag',currentOutlierFlag, ...
    'RepairedDropoutFlag',repairedDropoutFlag, ...
    'CandidateDelaySamples',candidateHistory, ...
    'EstimatedDelaySamples',estimatedDelay, ...
    'BestDelayScore_m',bestScore, ...
    'SecondDelayScore_m',secondScore, ...
    'StableCandidateCount',stableCountHistory, ...
    'RelockStableCandidateCount',relockStableCountHistory, ...
    'LockedMask',lockedMask, ...
    'LockSample',lockSample, ...
    'LockTime_s',lockTime, ...
    'RelockCount',relockCount, ...
    'DeadlineLockUsed',deadlineLockUsed, ...
    'DeadlineDecisionUsesFiniteCumulativeMinimumOnly',true, ...
    'RecoverablePointCount',recoverablePointCount, ...
    'DetectedOutlierCount',nnz(currentOutlierFlag), ...
    'RepairedDropoutCount',nnz(repairedDropoutFlag), ...
    'MeanControllerReliability',mean(controllerReliability,'all'), ...
    'NoOracleControllerInputs',true, ...
    'UsesOnlyCurrentAndPastPackets',true, ...
    'UsesOnlyRealizedRoadHistory',true);
end

