function [val,ok,hMask,sMask,stats]=force_qp(v,nom,K,hMask,sMask,mode,profile)
f=K.linear*v-2*nom;b=K.fixed+K.bounds*v;u=-K.Hih*f;val=u(1);ok=true;
stats=zeros(1,9);stats(1:2)=-999;stats(3:4)=[nnz(hMask) nnz(sMask)];
if all(abs(u)<=1)&&all(K.HardA*u<=b+1e-10)
 hMask(:)=false;sMask(:)=false;return
end
opt=mpcActiveSetOptions;opt.UseHessianAsInput=false;opt.ConstraintTolerance=1e-10;opt.MaxIterations=300;
if all(b>=K.rowMin-1e-9)
 t=solver_clock(profile);bh=[b;ones(22,1)];
 [y,flag,hMask,retry,cert]=solve(K.Ih,K.Ah,K.Gh,K.Dh,u,f,bh,hMask,mode,opt);
 stats(1)=double(flag);stats(5)=solver_clock(profile)-t;stats(7)=double(retry);stats(9)=double(cert);
 if flag>0,val=min(1,max(-1,y(1)));ok=max(K.Ah*y-bh)<=1e-7;sMask(:)=false;return;end
 if flag~=-1,ok=false;return;end
else
 hMask(:)=false;
end
t=solver_clock(profile);bs=[b;ones(22,1);0;0];fs=[f;0;0];
[y,flag,sMask,retry,cert]=solve(K.Is,K.As,K.Gs,K.Ds,[u;0;0],fs,bs,sMask,mode,opt);
stats(2)=double(flag);stats(6)=solver_clock(profile)-t;stats(8)=double(retry);stats(9)=stats(9)+2*double(cert);
ok=flag>0 && max(K.As*y-bs)<=1e-7;val=min(1,max(-1,y(1)));
end
function [y,flag,mask,retry,cert]=solve(L,A,G,D,u,f,b,mask,mode,opt)
n=numel(u);retry=false;cert=false;ix=find(mask);if mode==0,mask(:)=false;end
if mode==2 && ~isempty(ix)
  [R,bad]=chol(G(ix,ix));
  if bad==0
    lam=R\(R.'\(A(ix,:)*u-b(ix)));y=u-D(:,ix)*lam;
    if all(lam>=0)&&max(A*y-b)<=1e-10 && max(abs(A(ix,:)*y-b(ix)))<=1e-10
        flag=int32(1);cert=true;return
    end
  end
end
initial=mask;[y,flag,mask]=mpcActiveSetSolver(L,f,A,b,zeros(0,n),zeros(0,1),initial,opt);
if any(initial) && (flag<=0 || max(A*y-b)>1e-7)
 retry=true;[y,flag,mask]=mpcActiveSetSolver(L,f,A,b,zeros(0,n),zeros(0,1),false(size(initial)),opt);
end
if flag<=0,mask(:)=false;end
end
