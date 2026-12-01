function s=rollout_prefix(d,p,models,pair,arms,W,act,n)
fields=["t","zr","idealP50","rawP50","recoveredP50","transportValidity","taps","rawScore"];
for f=fields,d.(f)=d.(f)(1:n+1,:);end
s=closed_loop(d,p,models,pair,arms,W(1:n+1,:),act,80);
end
