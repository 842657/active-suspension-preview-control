function [agent,observationInfo,actionInfo] = ...
    create_tuned_sac_agent(cfg,candidate)

observationInfo = rlNumericSpec([6 1], ...
    'LowerLimit',-5*ones(6,1),'UpperLimit',5*ones(6,1));
observationInfo.Name = 'normalized_no_preview_observation';
observationInfo.Description = [ ...
    'Normalized sprung velocity, sprung acceleration, suspension deflection, ' ...
    'relative velocity, tire deflection, and previous actuator force'];
actionInfo = rlNumericSpec([1 1],'LowerLimit',-1,'UpperLimit',1);
actionInfo.Name = 'normalized_actuator_command';
actionInfo.Description = 'Normalized force command scaled to plus or minus 3000 N';

agentOpts = local_agent_options(cfg,candidate);
if cfg.useWarmStart
    assert(isfile(cfg.warmStartAgentFile), ...
        'Warm-start checkpoint does not exist: %s',cfg.warmStartAgentFile);
    source = load(cfg.warmStartAgentFile);
    if isfield(source,'saved_agent')
        sourceAgent = source.saved_agent;
    elseif isfield(source,'agent')
        sourceAgent = source.agent;
    else
        error('Warm-start file does not contain saved_agent or agent.');
    end
    if isfield(cfg,'directAgentWarmStart') && cfg.directAgentWarmStart
        agent = sourceAgent;
        agent = local_apply_agent_options(agent,cfg,candidate);
    else
        actor = getActor(sourceAgent);
        critics = getCritic(sourceAgent);
        agent = rlSACAgent(actor,critics,agentOpts);
    end
    observationInfo = getObservationInfo(agent);
    actionInfo = getActionInfo(agent);
else
    initOpts = rlAgentInitializationOptions( ...
        'NumHiddenUnit',cfg.hiddenUnits,'Normalization','none');
    agent = rlSACAgent(observationInfo,actionInfo,initOpts,agentOpts);
end
agent.UseExplorationPolicy = true;
end

function agent = local_apply_agent_options(agent,cfg,candidate)
agent.AgentOptions.SampleTime = cfg.Ts;
agent.AgentOptions.DiscountFactor = cfg.discountFactor;
agent.AgentOptions.TargetSmoothFactor = candidate.TargetSmoothFactor;
agent.AgentOptions.TargetUpdateFrequency = cfg.targetUpdateFrequency;
agent.AgentOptions.ExperienceBufferLength = cfg.experienceBufferLength;
agent.AgentOptions.MiniBatchSize = cfg.miniBatchSize;
agent.AgentOptions.NumWarmStartSteps = cfg.numWarmStartSteps;
agent.AgentOptions.ResetExperienceBufferBeforeTraining = true;
agent.AgentOptions.NumEpoch = cfg.numEpoch;
agent.AgentOptions.MaxMiniBatchPerEpoch = candidate.MaxMiniBatchPerEpoch;
agent.AgentOptions.LearningFrequency = cfg.learningFrequency;
agent.AgentOptions.PolicyUpdateFrequency = candidate.PolicyUpdateFrequency;
agent.AgentOptions.UseCriticTargetEntropy = cfg.useCriticTargetEntropy;
agent.AgentOptions.EntropyWeightOptions.LearnRate = candidate.EntropyLearnRate;
agent.AgentOptions.EntropyWeightOptions.TargetEntropy = candidate.TargetEntropy;
agent.AgentOptions.EntropyWeightOptions.GradientThreshold = cfg.gradientThreshold;
agent.AgentOptions.ActorOptimizerOptions.LearnRate = candidate.ActorLearnRate;
agent.AgentOptions.ActorOptimizerOptions.GradientThreshold = cfg.gradientThreshold;
for k = 1:numel(agent.AgentOptions.CriticOptimizerOptions)
    agent.AgentOptions.CriticOptimizerOptions(k).LearnRate = candidate.CriticLearnRate;
    agent.AgentOptions.CriticOptimizerOptions(k).GradientThreshold = ...
        cfg.gradientThreshold;
end
agent.AgentOptions.InfoToSave.ExperienceBuffer = false;
agent.AgentOptions.InfoToSave.Optimizer = true;
agent.AgentOptions.InfoToSave.PolicyState = true;
agent.AgentOptions.InfoToSave.Target = true;
end

function opts = local_agent_options(cfg,candidate)
opts = rlSACAgentOptions;
opts.SampleTime = cfg.Ts;
opts.DiscountFactor = cfg.discountFactor;
opts.TargetSmoothFactor = candidate.TargetSmoothFactor;
opts.TargetUpdateFrequency = cfg.targetUpdateFrequency;
opts.ExperienceBufferLength = cfg.experienceBufferLength;
opts.MiniBatchSize = cfg.miniBatchSize;
opts.NumWarmStartSteps = cfg.numWarmStartSteps;
opts.ResetExperienceBufferBeforeTraining = true;
opts.NumEpoch = cfg.numEpoch;
opts.MaxMiniBatchPerEpoch = candidate.MaxMiniBatchPerEpoch;
opts.LearningFrequency = cfg.learningFrequency;
opts.PolicyUpdateFrequency = candidate.PolicyUpdateFrequency;
opts.UseCriticTargetEntropy = cfg.useCriticTargetEntropy;
opts.EntropyWeightOptions.EntropyWeight = candidate.EntropyWeight;
opts.EntropyWeightOptions.LearnRate = candidate.EntropyLearnRate;
opts.EntropyWeightOptions.TargetEntropy = candidate.TargetEntropy;
opts.EntropyWeightOptions.GradientThreshold = cfg.gradientThreshold;
opts.ActorOptimizerOptions.LearnRate = candidate.ActorLearnRate;
opts.ActorOptimizerOptions.GradientThreshold = cfg.gradientThreshold;
for k = 1:numel(opts.CriticOptimizerOptions)
    opts.CriticOptimizerOptions(k).LearnRate = candidate.CriticLearnRate;
    opts.CriticOptimizerOptions(k).GradientThreshold = cfg.gradientThreshold;
end
opts.InfoToSave.ExperienceBuffer = false;
opts.InfoToSave.Optimizer = true;
opts.InfoToSave.PolicyState = true;
opts.InfoToSave.Target = true;
end
