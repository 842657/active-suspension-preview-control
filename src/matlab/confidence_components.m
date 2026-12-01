function out = confidence_components( ...
    P50,validityMask,zr,cfg)

zr = zr(:);
assert(size(P50,1)==numel(zr) && isequal(size(P50),size(validityMask)), ...
    'Confidence inputs have inconsistent dimensions.');
N = size(P50,2); n = size(P50,1);
betaReal = max(cfg.confidenceBetaRealRatio*std(zr,0),1e-6);
prevP = zeros(N,1); eSmooth = 0;
cTc = zeros(n,1); cReal = zeros(n,1); cValid = zeros(n,1);
c = zeros(n,1); temporalError = zeros(n,1);
realizedError = zeros(n,1); smoothedRealizedError = zeros(n,1);

for k = 1:n
    p = P50(k,:).'; q = validityMask(k,:).';
    rmsP = sqrt(sum(p.*p)/N);
    if k==1
        temporalError(k) = 0;
    else
        temporalError(k) = (sum(abs(p(1:N-1)-prevP(2:N)))/(N-1))/ ...
            (rmsP+cfg.confidenceEpsilon);
    end
    cTc(k) = exp(-temporalError(k)/cfg.confidenceBetaTemporal);
    cValid(k) = min(1,max(0,sum(q)/N));
    if k>1
        % With exact alignment, the first preview point from the previous step corresponds to the current wheel position.
        % Initialize the smoothed error with the first observed error to avoid overstating initial confidence.
        realizedError(k) = prevP(1)-zr(k);
        if k==2
            eSmooth = abs(realizedError(k));
        else
            eSmooth = cfg.confidenceLambdaReal*eSmooth + ...
                (1-cfg.confidenceLambdaReal)*abs(realizedError(k));
        end
        cReal(k) = exp(-eSmooth/betaReal);
    else
        cReal(k) = 0;
    end
    prevP = p;
    c(k) = min(1,max(0,cValid(k)*cTc(k)*cReal(k)));
    smoothedRealizedError(k) = eSmooth;
end
out = struct('cTc',cTc,'cReal',cReal,'cValid',cValid,'c',c, ...
    'TemporalError',temporalError,'RealizedError_m',realizedError, ...
    'SmoothedRealizedError_m',smoothedRealizedError, ...
    'BetaReal_m',betaReal);
end

