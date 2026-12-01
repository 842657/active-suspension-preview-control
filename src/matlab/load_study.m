function [p,models,root]=load_study()
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
p=jsondecode(fileread(root+"/config/controller.json"));p.previewPolicyIndices=p.previewPolicyIndices(:).';
models=cell(3,3);
for j=1:3
    models{j,1}=load(root+"/models/preview_"+(2900+j)+".mat","A").A;
    models{j,2}=load(root+"/models/feedback_"+(2400+j)+".mat","B").B;
    models{j,3}=load(root+"/models/ideal_"+(2600+j)+".mat","A").A;
end
end
