function d=spatial_road(c)
% All speeds share the spatial harmonic coefficients for a given road seed and class.
period=1920;Fs=16000;v=c.Speed;w=round(c.Horizon*100);n=round(c.Duration*100)+1;
assert(v*(c.Duration+c.Horizon)<period && v==round(v));
harmonics=(ceil(.01*period):floor(1.6*period))';freq=harmonics/period;
g=struct('A',16e-6,'B',64e-6,'C',256e-6,'D',1024e-6);
stream=RandStream('mt19937ar','Seed',c.BaseSeed);
phase=2*pi*rand(stream,size(freq));amp=sqrt(2*g.(c.Grade)*(freq/.1).^(-2)/period);
divisor=gcd(v,period);count=Fs*period/divisor;bins=harmonics*v/divisor;
ft=zeros(count,1);ft(bins+1)=count*.5*(amp.*exp(1i*phase));ft(count-bins+1)=conj(ft(bins+1));
wave=real(ifft(ft));clear ft
idx=mod(0:(n+w-1)*160,count)+1;ext=wave(idx);ext=ext(:)-wave(1);
d.t=(0:n-1)'*.01;d.dense=ext(1:160*(n-1)+1);z=ext(1:160:end);d.zr=z(1:n);d.idealP50=z((1:n)'+(1:w));
end
