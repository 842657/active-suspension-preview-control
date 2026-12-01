function M=prediction_model(p,N)
% Use first-order hold for road height and zero-order hold for force, with 5 ms prediction steps and a 10 ms first control interval.
A=[0,1,0,0;-p.ks/p.ms,-p.cs/p.ms,p.ks/p.ms,p.cs/p.ms;0,0,0,1;...
    p.ks/p.mu,p.cs/p.mu,-(p.ks+p.kt)/p.mu,-p.cs/p.mu];
Bf=[0;1/p.ms;0;-1/p.mu]; Bz=[0;0;0;p.kt/p.mu];
Q=zeros(7); Q(1:4,1:4)=A; Q(1:4,5)=Bf; Q(1:4,6)=Bz; Q(6,7)=1;
E=expm(Q*.005);
M=struct('N',N,'A',E(1:4,1:4),'Bf',E(1:4,5),'Bz',E(1:4,6),'Bv',E(1:4,7),...
    'F0',p.F0,'kt',p.kt,'Fmax',p.Fmax,'StrokeLimit',.15,'Ts',p.Ts);
variables=N-1; m=2*N-2;
S=zeros(4,variables); M.StateSensitivity=zeros(4,variables,2*N);
M.LoadSensitivity=zeros(m,variables); M.StrokeSensitivity=zeros(m,variables);
M.AccelerationRow=[-p.ks/p.ms,-p.cs/p.ms,p.ks/p.ms,p.cs/p.ms];
M.AccelerationSensitivity=zeros(m,variables); M.ms=p.ms;
for k=1:2*N
    S=M.A*S; interval=ceil(k/2);
    if interval>1, S(:,interval-1)=S(:,interval-1)+M.Bf*p.Fmax; end
    M.StateSensitivity(:,:,k)=S;
    if k>2
        M.LoadSensitivity(k-2,:)=-p.kt*S(3,:)/p.F0;
        M.StrokeSensitivity(k-2,:)=(S(1,:)-S(3,:))/.15;
        M.AccelerationSensitivity(k-2,:)=M.AccelerationRow*S;
        M.AccelerationSensitivity(k-2,interval-1)=M.AccelerationSensitivity(k-2,interval-1)+p.Fmax/p.ms;
    end
end
D=diff(eye(variables),1,1);
M.HardH=2*(eye(variables)+.05*(D.'*D));
M.HardA=[-M.LoadSensitivity;M.StrokeSensitivity;-M.StrokeSensitivity];
M.SoftA=[M.HardA,[-ones(m,1);zeros(2*m,1)],[zeros(m,1);-ones(2*m,1)]];
M.Options=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex',...
    'ConstraintTolerance',1e-8,'OptimalityTolerance',1e-8,'MaxIterations',120);
end
