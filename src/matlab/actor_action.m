function u=actor_action(p,O)
O=single(O);
if p.Kind=="NP"
    mu=forward(p.Body,O);
else
    stable=tanh(forward(p.Stable,O(1:6,:)));
    np=p.Scale(1)*tanh(forward(p.LegacyNP,O(1:6,:)));
    pv=p.Scale(2)*tanh(forward(p.LegacyPV,O));
    residual=(stable+np)+pv;
    correction=p.Scale(3)*tanh(forward(p.Correction,O));
    mu=atanh(min(single(.999999),max(single(-.999999),correction+residual)));
end
u=tanh(double(mu));
end

function y=forward(b,x)
x=max(single(0),b{1,1}*x+b{1,2});
x=max(single(0),b{2,1}*x+b{2,2});
y=b{3,1}*x+b{3,2};
end
