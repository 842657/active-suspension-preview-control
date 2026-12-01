function authority = raw_input_weight(confidence,cfg)

c = min(1,max(0,confidence(:)));
low = cfg.gateAuthorityLowConfidence;
high = cfg.gateAuthorityHighConfidence;
assert(high>low,'Gate high threshold must exceed low threshold.');
x = min(1,max(0,(c-low)/(high-low)));
target = x.^2.*(3-2*x);
authority = zeros(size(target));
if isempty(target), return; end
enabled = false; hasArmed = false; highCount = 0; lowCount = 0;
lambda = cfg.gateAuthorityRecoveryLambda;
for k = 1:numel(target)
    if k==1, previousAuthority = 0; else, previousAuthority = authority(k-1); end
    if enabled
        if c(k)<=low, lowCount = lowCount+1; else, lowCount = 0; end
        if lowCount>=cfg.gateTripDwellSamples
            enabled = false; highCount = 0; lowCount = 0;
            authority(k) = 0;
        else
            authority(k) = lambda*previousAuthority + ...
                (1-lambda)*target(k);
        end
    else
        lowCount = 0;
        if c(k)>=high, highCount = highCount+1; else, highCount = 0; end
        requiredSamples = cfg.gateRearmDwellSamples;
        if ~hasArmed && k<=cfg.gateStartupWindowSamples
            requiredSamples = cfg.gateInitialArmSamples;
        end
        if highCount>=requiredSamples
            enabled = true; hasArmed = true;
            authority(k) = lambda*previousAuthority + ...
                (1-lambda)*target(k);
        else
            authority(k) = 0;
        end
    end
end
end

