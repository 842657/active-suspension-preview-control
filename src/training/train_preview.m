function agent=train_preview(pair,outputDir)
% Start from the initial preview expert and return the policy from the selected episode.
arguments
    pair (1,1) double {mustBeMember(pair,[1,2,3])}
    outputDir (1,1) string
end
assert(~isfolder(outputDir),'Choose a new training directory.');mkdir(outputDir);
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));addpath(root+"/src/matlab");
configs=jsondecode(fileread(root+"/config/training_preview.json"));cfg=configs(pair);
cfg.trainingRoadClasses=cellstr(string(cfg.trainingRoadClasses));
cfg.modelName='active_suspension_sac_stable_ideal_preview';load_system(root+"/models/training/"+cfg.modelName+".slx");
cleanup=onCleanup(@()close_system(cfg.modelName,0));
agent=load(root+"/models/training/initial_preview_"+cfg.controllerID+".mat",'agent').agent;
rng(cfg.controllerID,'twister');agent.UseExplorationPolicy=true;assignin('base','agent',agent);
environment=rlSimulinkEnv(cfg.modelName,[cfg.modelName '/RL Agent'],getObservationInfo(agent),getActionInfo(agent));
environment.ResetFcn=local_make_reset_fcn(cfg.modelName,cfg,fullfile(outputDir,'roads.csv'));environment.UseFastRestart='on';
savedAgentDir=fullfile(outputDir,'checkpoints');mkdir(savedAgentDir);
trainingOptions = rlTrainingOptions( ...
    'MaxEpisodes',cfg.newGradientTrainingEpisodes, ...
    'MaxStepsPerEpisode',cfg.maxStepsPerEpisode, ...
    'ScoreAveragingWindowLength',cfg.scoreAveragingWindowLength, ...
    'StopTrainingCriteria','EpisodeCount', ...
    'StopTrainingValue',cfg.newGradientTrainingEpisodes, ...
    'SaveAgentCriteria','EpisodeFrequency', ...
    'SaveAgentValue',cfg.saveAgentEveryEpisodes, ...
    'SaveAgentDirectory',savedAgentDir, ...
    'Verbose',false,'Plots','none','UseParallel',false, ...
    'SimulationStorageType','none');

history=train(agent,environment,trainingOptions);
chosen=[25,30,30];
if chosen(pair)<cfg.newGradientTrainingEpisodes
    v=load(fullfile(savedAgentDir,"Agent"+chosen(pair)+".mat"));agent=v.saved_agent;
end
agent.UseExplorationPolicy=false;
trainingFile=matfile(fullfile(outputDir,'selected.mat'),'Writable',true);
trainingFile.agent=agent;
trainingFile.history=history;
end
function resetFcn = local_make_reset_fcn(modelName,cfg,manifestFile)
episodeCounter = 0;
fid = fopen(manifestFile,'w');
assert(fid>=0,'Cannot create training episode manifest.');
fprintf(fid,['Episode,Stage,RoadSeed,RoadClass,Speed_mps,' ...
    'SprungMassScale,NoiseRatio,CorruptionSeed,CleanEpisode\n']);
fclose(fid);
resetFcn = @local_reset;
    function simIn = local_reset(simIn)
        episodeCounter = episodeCounter+1;
        stream = RandStream('mt19937ar','Seed', ...
            cfg.trainingSeedBase+episodeCounter);
        stage = 1+double(episodeCounter>cfg.curriculumStage1Episodes);
        classIndex = 1+mod(episodeCounter-1,numel(cfg.trainingRoadClasses));
        roadClass = cfg.trainingRoadClasses{classIndex};
        speed = cfg.trainingSpeedRange_mps(1) + ...
            diff(cfg.trainingSpeedRange_mps)*rand(stream);
        massScale = cfg.trainingMassScaleRange(1) + ...
            diff(cfg.trainingMassScaleRange)*rand(stream);
        cleanEpisode = rand(stream)<cfg.trainingCleanProbability;
        if cleanEpisode
            noiseRatio = 0;
        else
            noiseRatio = cfg.curriculumMaximumNoiseRatios(stage)*rand(stream);
        end
        roadSeed = cfg.trainingSeedBase+1000*episodeCounter;
        corruptionSeed = cfg.corruptionSeedBase+1000*episodeCounter;
        simIn = local_set_episode(simIn,modelName,cfg,roadSeed, ...
            string(roadClass),speed,massScale,cfg.trainingEpisodeDuration_s, ...
            noiseRatio,corruptionSeed);
        fid = fopen(manifestFile,'a');
        assert(fid>=0,'Cannot append the training episode manifest.');
        fprintf(fid,'%d,%d,%d,%s,%.12g,%.12g,%.12g,%d,%d\n', ...
            episodeCounter,stage,roadSeed,roadClass,speed,massScale, ...
            noiseRatio,corruptionSeed,cleanEpisode);
        fclose(fid);
    end
end

function simIn = local_set_episode(simIn,modelName,cfg,roadSeed,roadClass, ...
    speed,massScale,duration_s,noiseRatio,corruptionSeed)
[t,zr,idealP10] = sample_road( ...
    "random",cfg,roadSeed,roadClass,speed,duration_s);
[previewUsed,~] = noisy_policy_preview( ...
    idealP10,zr,noiseRatio,corruptionSeed,cfg);
ms = cfg.ms*massScale;
[Ad,Bde] = local_discrete_plant(ms,cfg.mu,cfg.ks,cfg.cs,cfg.kt,cfg.Ts);
names = {'Ts','episodeDuration_s','ms','mu','ks', ...
    'cs','kt','Fmax','previewScale', ...
    'observationClip','rewardScale','Ad','Bde','x0', ...
    'zr_input','preview_input'};
values = {cfg.Ts,duration_s,ms,cfg.mu,cfg.ks,cfg.cs,cfg.kt,cfg.Fmax, ...
    cfg.previewScale_m,cfg.observationClip,cfg.rewardScale,Ad,Bde, ...
    zeros(4,1),[t zr],[t previewUsed]};
for k = 1:numel(names)
    simIn = simIn.setVariable(names{k},values{k},'Workspace',modelName);
end
simIn = simIn.setModelParameter('StopTime',num2str(duration_s,'%.12g'));
end

function [Ad,Bde] = local_discrete_plant(ms,mu,ks,cs,kt,Ts)
A = [0 1 0 0; -ks/ms -cs/ms ks/ms cs/ms; 0 0 0 1; ...
    ks/mu cs/mu -(ks+kt)/mu -cs/mu];
B = [0 0; 1/ms 0; 0 0; -1/mu kt/mu];
sysd = c2d(ss(A,B,eye(4),zeros(4,2)),Ts,'zoh');
Ad = sysd.A; Bde = sysd.B;
end

