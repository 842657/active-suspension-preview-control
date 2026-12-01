function d=event_input(road,mode,p,root)
road=string(road);mode=upper(string(mode));
lock=readtable(root+"/data/roads/event_seeds.csv",TextType="string");
r=lock(lock.Road==road,:);assert(height(r)==1);r=table2struct(r);
spec=struct('Duration',60,'Horizon',.5,'Grade',r.Grade,'Speed',r.Speed,'RoadSeed',r.Seed);
d=dense_road(spec,.5);
[t,z,~,ideal]=sample_road("random",p,r.Seed,r.Grade,r.Speed,60);
assert(max(abs(d.zr-z))<1e-11);d.zr=z;d.idealP50=ideal;d.t=t;
if mode=="COMPOSITE"
    sched=jsondecode(fileread(root+"/config/event_schedule.json"));
    faults=jsondecode(fileread(root+"/config/fault_conditions.json"));
    r.Condition="COMPOSITE";
    [d.rawP50,d.transportValidity]=composite_input(t,z,ideal,r,p,faults,sched,0);
else
    assert(mode=="PACKET");d.t=t(1:1601);d.zr=z(1:1601);d.idealP50=ideal(1:1601,:);
    d.dense=d.dense(1:1600*160+1);
    [d.rawP50,d.transportValidity]=interrupt_packets(d.idealP50,[r.FirstLoss_ms,r.SecondLoss_ms]);
end
end
