function [t,zr,previewP10,previewP50,info] = ...
    sample_road(kind,cfg,seed,roadClass,speed_mps,duration_s)

arguments
    kind (1,1) string
    cfg (1,1) struct
    seed (1,1) double = 0
    roadClass (1,1) string = "C"
    speed_mps (1,1) double = 20
    duration_s (1,1) double = 20
end

kind = lower(kind);
extendedDuration_s = duration_s + cfg.previewTime_s;
tExtended = (0:cfg.Ts:extendedDuration_s).';
switch kind
    case "bump"
        zrExtended = zeros(size(tExtended));
        active = tExtended>=cfg.bumpStart_s & ...
            tExtended<=cfg.bumpStart_s+cfg.bumpDuration_s;
        tau = tExtended(active)-cfg.bumpStart_s;
        zrExtended(active) = cfg.bumpHeight_m/2 .* ...
            (1-cos(2*pi*tau/cfg.bumpDuration_s));
        info = struct('kind','Bump','roadClass','Bump','seed',0, ...
            'speed_mps',NaN,'duration_s',duration_s, ...
            'extendedDuration_s',extendedDuration_s);
    case "random"
        [zrExtended,roadInfo] = local_iso_road(roadClass,seed,speed_mps, ...
            cfg.Ts,extendedDuration_s);
        info = roadInfo;
        info.kind = 'Random';
        info.duration_s = duration_s;
        info.extendedDuration_s = extendedDuration_s;
    otherwise
        error('Unsupported road kind: %s',kind);
end

nControl = round(duration_s/cfg.Ts)+1;
t = (0:nControl-1).'*cfg.Ts;
zr = zrExtended(1:nControl);
previewP50 = zeros(nControl,cfg.previewFullPointCount);
for j = 1:cfg.previewFullPointCount
    previewP50(:,j) = zrExtended((1:nControl)+j);
end
previewP10 = previewP50(:,cfg.previewPolicyIndices);
info.Ts = cfg.Ts;
info.previewTime_s = cfg.previewTime_s;
info.previewPolicyIndices = cfg.previewPolicyIndices;
info.previewPolicyOffsets_s = cfg.previewPolicyIndices*cfg.Ts;
info.actualRoadRMS_m = rms(zr);
end

function [zr,roadInfo] = local_iso_road(roadClass,seed,speed_mps,Ts,duration_s)
GdMap = struct('A',16e-6,'B',64e-6,'C',256e-6,'D',1024e-6);
roadClass = upper(char(roadClass));
assert(isfield(GdMap,roadClass),'Road class must be A, B, C, or D.');
Gd0 = GdMap.(roadClass); n0 = 0.1; waviness = 2;
dx = speed_mps*Ts;
sampleCount = floor(duration_s/Ts)+1;
fftCount = 2^nextpow2(max(sampleCount,256));
fftLength = fftCount*dx; dn = 1/fftLength;
previousRng = rng;
cleanup = onCleanup(@() rng(previousRng)); %#ok<NASGU>
rng(seed,'twister');
X = zeros(fftCount,1);
maxIndex = floor((fftCount-1)/2);
for k = 1:maxIndex
    n = k*dn;
    if n>=0.01 && n<=min(2,0.999/(2*dx))
        G = Gd0*(n/n0)^(-waviness);
        amplitude = fftCount*sqrt(0.5*G*dn);
        phase = 2*pi*rand;
        X(k+1) = amplitude*exp(1i*phase);
        X(fftCount-k+1) = conj(X(k+1));
    end
end
fullRoad = real(ifft(X));
zr = fullRoad(1:sampleCount); zr = zr-mean(zr);
initialRoadHeight_m = zr(1); zr = zr-initialRoadHeight_m; zr = zr(:);
roadInfo = struct('roadClass',roadClass,'seed',seed, ...
    'speed_mps',speed_mps,'Gd0_m3',Gd0, ...
    'referenceSpatialFrequency_per_m',n0,'waviness',waviness, ...
    'dx_m',dx,'verticalDatum','FirstSampleZero', ...
    'removedInitialRoadHeight_m',initialRoadHeight_m);
end

