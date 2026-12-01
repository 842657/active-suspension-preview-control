function [val,ok,duplicate]=constrained_force(x,q,z,rel,g,f,o,nom,recent)
%#codegen
K=coder.load('force_constants.mat');r=[z;z+f*rel+o];[xx,held,rr]=predict(x,q,r,K);
[val,ok]=solve(xx,held,rr,nom,K);duplicate=false;
assert(g==f && o==0 && isinf(recent));
end
function [xx,h,r]=predict(x,q,r,K)
xx=x;h=q(1);for j=1:2
 slope=(r(2)-r(1))/.01;for k=0:1,xx=K.A*xx+K.Bf*h+K.Bz*(r(1)+k*.005*slope)+K.Bv*slope;end
 h=K.Fmax*(q(j+1)/K.Fmax);r=[r(2:end);r(end)];
end
end
function [u,ok]=solve(x,h,r,nom,K)
[u,ok,~,~,~]=force_qp([x;h;r],nom,K,false(88,1),false(90,1),0,false);
end
