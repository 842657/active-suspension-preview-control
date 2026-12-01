function [t,zr,roadInfo] = generate_iso_road_training(roadClass,seed,speed_mps,Ts,duration_s)

GdMap = struct('A',16e-6,'B',64e-6,'C',256e-6,'D',1024e-6);
roadClass = upper(char(roadClass));
assert(isfield(GdMap,roadClass),'Road class must be A, B, C, or D.');
Gd0 = GdMap.(roadClass);
n0 = 0.1; waviness = 2;
dx = speed_mps*Ts;
sampleCount = floor(duration_s/Ts)+1;
spatialLength = max((sampleCount-1)*dx,dx);
fftCount = 2^nextpow2(max(sampleCount,256));
fftLength = fftCount*dx;
dn = 1/fftLength;

previousRng = rng;
cleanup = onCleanup(@() rng(previousRng)); %#ok<NASGU>
rng(seed,'twister');

X = zeros(fftCount,1);
maxIndex = floor((fftCount-1)/2);
for k = 1:maxIndex
    n = k*dn;
    if n >= 0.01 && n <= min(2,0.999/(2*dx))
        G = Gd0*(n/n0)^(-waviness);
        amplitude = fftCount*sqrt(0.5*G*dn);
        phase = 2*pi*rand;
        X(k+1) = amplitude*exp(1i*phase);
        X(fftCount-k+1) = conj(X(k+1));
    end
end
fullRoad = real(ifft(X));
zr = fullRoad(1:sampleCount);
zr = zr-mean(zr);
t = (0:sampleCount-1).'*Ts;

roadInfo = struct('roadClass',roadClass,'seed',seed, ...
    'speed_mps',speed_mps,'Ts',Ts,'duration_s',duration_s, ...
    'Gd0_m3',Gd0,'referenceSpatialFrequency_per_m',n0, ...
    'waviness',waviness,'dx_m',dx,'spatialLength_m',spatialLength, ...
    'rmsRoad_m',sqrt(mean(zr.^2)));
end
