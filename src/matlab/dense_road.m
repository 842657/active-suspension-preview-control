function d=dense_road(c,extension)
n=round(c.Duration/.01)+1;d.t=(0:n-1)'*.01;w=round(c.Horizon/.01);duration=c.Duration;
if c.Grade=="BUMP"
    td=(0:(n-1)*160)'*.01/160;F=@(t) .025*(1-cos(2*pi*(t-2)/.25)).*(t>=2&t<=2.25);
    d.dense=F(td);d.zr=F(d.t);d.idealP50=F(d.t+(1:w)*.01);return
end
g=struct('A',16e-6,'B',64e-6,'C',256e-6,'D',1024e-6);gd=g.(c.Grade);
base=c.RoadSeed;
    N=2^nextpow2(max(round((duration+extension)/.01)+1,256));dx=.01*c.Speed;dn=1/(N*dx);
    kk=(1:floor((N-1)/2))';nu=kk*dn;use=nu>=.01 & nu<=min(2,.999/(2*dx));kk=kk(use);nu=nu(use);
    stream=RandStream('mt19937ar','Seed',base);a=N*sqrt(.5*gd*(nu/.1).^(-2)*dn).*exp(2i*pi*rand(stream,numel(kk),1));
    count=N*160;ft=zeros(count,1);ft(kk+1)=a*160;ft(count-kk+1)=conj(ft(kk+1));wave=real(ifft(ft));idx=mod(0:(n+w-1)*160,count)+1;ext=wave(idx);ext=ext(:)-wave(1);d.dense=ext(1:160*(n-1)+1);z=ext(1:160:end);d.zr=z(1:n);d.idealP50=z((1:n)'+(1:w));
end
