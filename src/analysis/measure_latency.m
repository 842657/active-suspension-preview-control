function duration_ms=measure_latency(road,mode,pair,steps)
% Time from packet receipt to enqueueing the force request.
arguments
    road (1,1) string {mustBeMember(road,["XPB01","XPC01","XPD01"])}
    mode (1,1) string {mustBeMember(mode,["COMPOSITE","PACKET"])}
    pair (1,1) double {mustBeMember(pair,[1 2 3])}
    steps (1,1) double {mustBePositive} = inf
end
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));addpath(root+"/src/matlab");
[p,models]=load_study();m=prediction_model(p,12);m.StrokeTarget=.8;
corpus=load(root+"/data/resources/calls/"+road+"_"+mode+"_"+pair+".mat","X","beta");
input=load(root+"/data/signals/XP/"+road+"/"+lower(mode)+"/input.mat");
st=online_start(p,corpus.beta);A=models{pair,1};B=models{pair,2};
for k=1:150
    [st,~]=online_tick(st,input.rawP50(k,:),input.transportValidity(k,:),input.zr(k),corpus.X(:,k),A,B,p,m);
end
st=online_start(p,corpus.beta);n=min(steps,numel(input.t)-1);assert(n==fix(n));
duration_ms=zeros(n,1);issued=zeros(n,1);
for k=1:n
    packet=input.rawP50(k,:);valid=input.transportValidity(k,:);z=input.zr(k);x=corpus.X(:,k);
    timer=tic;[st,issued(k),a,rec,taps,guard]=online_tick(st,packet,valid,z,x,A,B,p,m);duration_ms(k)=1000*toc(timer);
end
end
