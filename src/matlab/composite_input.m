function [raw,valid,windows,labels]=composite_input(t,zr,ideal,c,cfg,faults,P,hOffset)

% A horizon longer than 0.5 s uses a second block of 50 points.
n=numel(t);sigma=std(zr,0);driftCfg=cfg;driftCfg.analysisStart_s=0;
assert(size(ideal,2)==50);
f = P.Fault;
starts = round(f.Start_s(:)/cfg.Ts)+c.OffsetSamples;
stops = starts+round(f.SoloDuration_s/cfg.Ts);
overlapStart = round(f.OverlapStart_s/cfg.Ts)+c.OffsetSamples;
overlapStop = overlapStart+round(f.OverlapDuration_s/cfg.Ts);
schedule = struct('Starts',starts,'Stops',stops,'OverlapStart',overlapStart,'OverlapStop',overlapStop);
sample = (0:n-1)';
factors = 'TRV';
order = char(c.Order);
pair = char(c.Overlap);
activeSolo = false(n,3);
activeOverlap = false(n,3);
condition = c.Condition;
if condition ~= "CLEAN"
    soloCondition = ["TEMPORAL","BIAS","MISSING"];
    for k = 1:3
        slot = find(order == factors(k));
        if condition == "COMPOSITE" || condition == soloCondition(k)
            activeSolo(:,k) = sample >= starts(slot) & sample < stops(slot);
        end
        if condition == "COMPOSITE" && contains(pair,factors(k))
            activeOverlap(:,k) = sample >= overlapStart & sample < overlapStop;
        end
    end
end
assert(all(sum(activeSolo,2) <= 1) && all(sum(activeOverlap,2) <= 2));
assert(~any(activeSolo & activeOverlap,'all'));

% Individual and composite faults share the random streams for each road.
stream = RandStream('mt19937ar','Seed',c.TemporalSeed);
xi = randn(stream,n,1);
x = xi;
rho = exp(-cfg.Ts/f.FarTau_s);
for k = 2:n, x(k) = rho*x(k-1)+sqrt(1-rho^2)*xi(k); end
x = min(f.ProcessClipSD,max(-f.ProcessClipSD,x));
h = (hOffset+(1:50))*cfg.Ts;
w = min(1,max(0,(h-f.FarZeroThrough_s)/(f.FarFullFrom_s-f.FarZeroThrough_s)));
w = .5-.5*cos(pi*w);
far = sigma*x.*(f.FarAmplitudeSigma*taper(activeSolo(:,1),cfg.Ts,f.Ramp_s) ...
    + f.FarOverlapAmplitudeSigma*taper(activeOverlap(:,1),cfg.Ts,f.Ramp_s));
bias = c.BiasSign*sigma*(f.BiasSigma*taper(activeSolo(:,2),cfg.Ts,f.Ramp_s) ...
    + f.BiasOverlapSigma*taper(activeOverlap(:,2),cfg.Ts,f.Ramp_s));
unmasked = ideal + far*w + bias;
stream = RandStream('mt19937ar','Seed',c.MissingSeed);
dropProb = f.MissingRate*activeSolo(:,3)+f.MissingOverlapRate*activeOverlap(:,3);
valid = rand(stream,n,50) >= dropProb;
packet = false(n,1);
if any(activeSolo(:,3))
    start = starts(order=='V');
    for relative = f.PacketStartsRelative_s(:).'
        k0 = start+round(relative/cfg.Ts);
        packet = packet | (sample >= k0 & sample < k0+round(f.PacketDuration_s/cfg.Ts));
    end
end
assert(all(activeSolo(packet,3)));
valid(packet,:) = false;
raw = unmasked;
last = repmat(zr(1),1,50);
for k = 1:n
    ok = valid(k,:);
    last(ok) = unmasked(k,ok);
    raw(k,~ok) = last(~ok);
end
assert(isequal(raw(valid),unmasked(valid)) && all(isfinite(raw),'all'));
active = activeSolo | activeOverlap;
assert(isequal(raw(~any(active,2),:),ideal(~any(active,2),:)));
assert(all(valid(~active(:,3),:),'all'));
temporalOnly = active(:,1) & ~active(:,2) & ~active(:,3);
assert(isequal(raw(temporalOnly,h<=f.FarZeroThrough_s),ideal(temporalOnly,h<=f.FarZeroThrough_s)));
if condition == "MISSING", assert(isequal(raw(valid),ideal(valid))); end

sample = (0:numel(t)-1)';
order = char(c.Order);
masks = [true(size(t)), t<2];
labels = ["FULL","STARTUP"];
active = false(size(t));
for tag=["T","R","V"]
    slot = find(order==char(tag));
    a = schedule.Starts(slot);
    b = schedule.Stops(slot);
    mask = sample>=a & sample<b;
    active = active | mask;
    masks(:,end+1) = mask; %#ok<AGROW>
    labels(end+1) = "SOLO_"+tag; %#ok<AGROW>
    if tag=="R"
        condition = faults.DriftCondition;
        condition.FaultStart_s = t(a+1);
        p = drift_input(ideal,zr,t,condition,c.DriftSeed,driftCfg);
        raw(mask,:) = p(mask,:);
        valid(mask,:) = true;
    elseif tag=="V"
        [p,q] = mixed_fault(ideal,zr,faults.StaticCondition,c.MaskSeed,cfg);
        raw(mask,:) = p(mask,:);
        valid(mask,:) = q(mask,:);
    end
end
overlap = sample>=schedule.OverlapStart & sample<schedule.OverlapStop;
active = active | overlap;
masks(:,end+1) = overlap;
labels(end+1) = "OVERLAP_"+c.Overlap;
masks(:,end+1) = sample>=schedule.OverlapStop;
labels(end+1) = "FINAL_RECOVERY";
% Hold the last valid value across event boundaries.
last = repmat(zr(1),1,50);
for k=1:numel(t)
    good=valid(k,:);
    last(good)=raw(k,good);
    raw(k,~good)=last(~good);
end
assert(isequal(raw(~active,:),ideal(~active,:)) && all(valid(~active,:),'all'));
windows=masks;
end
function e = taper(active,Ts,ramp)
e = zeros(size(active));
ix = find(active);
if isempty(ix), return; end
assert(all(diff(ix)==1));
offset = (ix-ix(1))*Ts;
remaining = (ix(end)+1-ix)*Ts;
u = min(1,min(offset,remaining)/ramp);
e(ix) = .5-.5*cos(pi*u);
end
