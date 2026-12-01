function agent=train_feedback(seed,outputDir)
arguments
    seed (1,1) double {mustBeMember(seed,[2401,2402,2403])}
    outputDir (1,1) string
end
assert(~isfolder(outputDir),'Choose a new training directory.');mkdir(outputDir);
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
x=jsondecode(fileread(root+"/config/training_feedback.json"));cfg=x.common;
modelName='active_suspension_sac_stability_tuning';load_system(root+"/models/training/"+modelName+".slx");
cleanup=onCleanup(@()close_system(modelName,0));rng(seed,'twister');
cfg.roadClasses=cellstr(string(cfg.roadClasses));cfg.trainingEpisodeOffset=0;
for stage=1:3
    cfg.useWarmStart=stage>1;cfg.directAgentWarmStart=stage==3;
    if stage>1,cfg.warmStartAgentFile=fullfile(outputDir,"stage"+(stage-1)+".mat");end
    param=x.stages(stage);
    [agent,obs,act]=create_tuned_sac_agent(cfg,param);
    assignin('base','agent',agent);
    if stage==1,env=rlSimulinkEnv(modelName,[modelName '/RL Agent'],obs,act);env.UseFastRestart='on';end
    env.ResetFcn=make_sac_tuning_reset_fcn(modelName,cfg,param,seed);
    name=fullfile(outputDir,"checkpoints_stage"+stage);mkdir(name);
    opts=local_training_options(cfg,x.episodes(stage),name);
    history=train(agent,env,opts);
    trainingFile=matfile(fullfile(outputDir,"stage"+stage+".mat"),'Writable',true);
    trainingFile.agent=agent;
    trainingFile.history=history;
    cfg.trainingEpisodeOffset=cfg.trainingEpisodeOffset+x.episodes(stage);
end
end
function options = local_training_options(cfg,maxEpisodes,checkpointDir)
options = rlTrainingOptions( ...
    'MaxEpisodes',maxEpisodes, ...
    'MaxStepsPerEpisode',cfg.maxStepsPerEpisode, ...
    'ScoreAveragingWindowLength',min(cfg.scoreWindow,maxEpisodes), ...
    'StopTrainingCriteria','EpisodeCount', ...
    'StopTrainingValue',maxEpisodes, ...
    'SaveAgentCriteria','EpisodeFrequency', ...
    'SaveAgentValue',cfg.saveAgentEveryEpisodes, ...
    'SaveAgentDirectory',checkpointDir, ...
    'Verbose',false,'Plots','none','UseParallel',false, ...
    'SimulationStorageType','none');
end

