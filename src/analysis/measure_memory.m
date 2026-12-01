function T=measure_memory(code,pair,rep)
% Load the input data before measuring the baseline working set.
arguments
    code (1,1) string {mustBeMember(code,["NonPreview","IdealPreview","UngatedPreview","Proposed"])}
    pair (1,1) double {mustBeMember(pair,[1 2 3])}
    rep (1,1) double {mustBeInteger,mustBePositive}
end
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(root+"/src/matlab");load(root+"/data/resources/memory_inputs.mat",'packet','vv','z','br','obs');
pre=measure();v=struct;
if code=="NonPreview" || code=="Proposed",v.B=load(root+"/models/feedback_"+(2400+pair)+".mat").B;end
if code=="IdealPreview",v.A=load(root+"/models/ideal_"+(2600+pair)+".mat").A;
elseif code=="UngatedPreview" || code=="Proposed",v.A=load(root+"/models/preview_"+(2900+pair)+".mat").A;end
if code=="Proposed"
    C=load(root+"/config/online_constants.mat");p=C.pd;M=C.M;st=online_start(p,br);
end
loaded=measure();
for k=1:1000
    o=min(5,max(-5,obs(k,:).'));
    if code=="Proposed"
        X=[z(k)+.05*o(5)+.15*o(3);o(1);z(k)+.05*o(5);o(1)-2*o(4)];
        [st,u]=online_tick(st,packet(k,:),vv(k,:),z(k),X,v.A,v.B,p,M);
    elseif code=="NonPreview",u=actor_action(v.B,o);
    else,u=actor_action(v.A,[o;zeros(10,1);1]);end
end
assert(isfinite(u));after=measure();
T=table(code,pair,rep,feature('getpid'),pre(1),loaded(1),after(1),pre(2),loaded(2),after(2),pre(3),loaded(3),after(3),after(4),VariableNames={'System','Pair','Repetition','PID','MatlabBefore','MatlabLoaded','MatlabWarm','WorkingSetBefore','WorkingSetLoaded','WorkingSetWarm','PrivateBefore','PrivateLoaded','PrivateWarm','ProcessPeakWorkingSet'});
target=root+"/build/memory";if ~isfolder(target),mkdir(target);end
writetable(T,fullfile(target,code+"_p"+pair+"_r"+rep+".csv"));
end
function v=measure()
pr=System.Diagnostics.Process.GetCurrentProcess();pr.Refresh();a=memory();
v=double([a.MemUsedMATLAB,double(pr.WorkingSet64),double(pr.PrivateMemorySize64),double(pr.PeakWorkingSet64)]);
end
