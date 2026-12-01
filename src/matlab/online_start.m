function s=online_start(p,betaReal)
% R uses the offline error normalization scale for this road.
s=struct;s.k=0;s.mean=0;s.M2=0;s.betaReal=betaReal;s.z=zeros(50,1);
s.raw=zeros(50);s.valid=false(50);s.support=false(50);s.rec=zeros(50);
s.pre=zeros(1,50);s.preOk=false(1,50);s.usable=false;
D=p.delayEstimatorMaximumSamples+1;s.sum=zeros(1,D);s.count=zeros(1,D);
s.lastCandidate=-1;s.streak=0;s.locked=false;s.lag=0;s.relock=-1;s.relockCount=0;
s.earnedCount=zeros(1,50);s.earnedValue=zeros(1,50);s.eSmooth=0;
s.gates=zeros(3,5);s.filter=zeros(1,3);s.queue=zeros(3,1);s.prior=0;
s.guardUntil=0;s.cross=0;s.square=0;
end
