function [d,alpha]=receive_preview(d,p,betaT)
if p.previewFullPointCount==50
    [d.recoveredP50,d.reliability,d.recovery]=recover_preview(d.rawP50,d.transportValidity,d.zr,d.t,p);
else
    [d.recoveredP50,d.reliability,d.recovery]=recover_variable_preview(d.rawP50,d.transportValidity,d.zr,d.t,p);
    d.recovery.RecoveredBeforeAlignmentP50=d.recovery.RecoveredBeforeAlignment;
end
recoveryInfo=d.recovery;recoveryInfo.LockedMask(recoveryInfo.RecoverablePointCount==0)=false;
d.taps=policy_taps(d.recoveredP50,d.reliability,recoveryInfo,p);
d.confidence=confidence_components(d.recoveredP50,d.reliability,d.zr,p);
[alpha,d.score,d.components]=confidence_weight(d,p,"TRV",betaT);d.rawScore=nan(size(d.t));
end
