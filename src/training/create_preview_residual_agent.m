function [agent,initialization,initialParameters] = ...
    create_preview_residual_agent(sourceAgent,cfg)

sourceAgent.UseExplorationPolicy = false;
sourceActor = getActor(sourceAgent);
sourceNet = getModel(sourceActor);
graph = layerGraph(sourceNet);
assert(any(string({graph.Layers.Name})=="mean_output"), ...
    'Missing ideal-preview actor mean_output.');
graph = removeLayers(graph,'mean_output');

correctionLayers = [
    fullyConnectedLayer(cfg.correctionHiddenUnits(1), ...
        'Name','correction_fc_1')
    reluLayer('Name','correction_relu_1')
    fullyConnectedLayer(cfg.correctionHiddenUnits(2), ...
        'Name','correction_fc_2')
    reluLayer('Name','correction_relu_2')
    fullyConnectedLayer(1,'Name','correction_raw', ...
        'WeightsInitializer','zeros','BiasInitializer','zeros')
    tanhLayer('Name','correction_tanh')
    scalingLayer('Name','correction_scale', ...
        'Scale',cfg.correctionNormalizedActionLimit)
    additionLayer(2,'Name','adapted_action_sum')
    functionLayer(@local_safe_atanh,'Name','mean_output', ...
        'Formattable',true)];
graph = addLayers(graph,correctionLayers);
graph = connectLayers(graph,'observation','correction_fc_1');
graph = connectLayers(graph,'residual_action_sum','adapted_action_sum/in2');
net = dlnetwork(graph);

observationInfo = getObservationInfo(sourceAgent);
actionInfo = getActionInfo(sourceAgent);
actor = rlContinuousGaussianActor(net,observationInfo,actionInfo, ...
    'ObservationInputNames','observation', ...
    'ActionMeanOutputNames','mean_output', ...
    'ActionStandardDeviationOutputNames','stable_std_output');
agent = rlSACAgent(actor,getCritic(sourceAgent),sourceAgent.AgentOptions);
agent.UseExplorationPolicy = false;

agent.AgentOptions.ActorOptimizerOptions.LearnRate = cfg.actorLearnRate;
for k = 1:numel(agent.AgentOptions.CriticOptimizerOptions)
    agent.AgentOptions.CriticOptimizerOptions(k).LearnRate = ...
        cfg.criticLearnRate;
end
agent.AgentOptions.EntropyWeightOptions.LearnRate = cfg.entropyLearnRate;
agent.AgentOptions.EntropyWeightOptions.EntropyWeight = cfg.entropyWeight;
agent.AgentOptions.EntropyWeightOptions.TargetEntropy = cfg.targetEntropy;
agent.AgentOptions.TargetSmoothFactor = cfg.targetSmoothFactor;
agent.AgentOptions.PolicyUpdateFrequency = cfg.policyUpdateFrequency;
agent.AgentOptions.MaxMiniBatchPerEpoch = cfg.maxMiniBatchPerEpoch;
agent.AgentOptions.NumWarmStartSteps = cfg.numWarmStartSteps;
agent.AgentOptions.ResetExperienceBufferBeforeTraining = ...
    cfg.resetExperienceBufferBeforeTraining;

zeroObservation = zeros(observationInfo.Dimension,'single');
for k = 1:cfg.actorPrimeCallCount
    getAction(sourceAgent,{zeroObservation});
    getAction(agent,{zeroObservation});
end
stream = RandStream('mt19937ar','Seed',cfg.controllerID*1000+1);
maximumDifference = 0;
for k = 1:128
    observation = single(2*rand(stream,observationInfo.Dimension)-1);
    sourceAction = getAction(sourceAgent,{observation});
    adaptedAction = getAction(agent,{observation});
    maximumDifference = max(maximumDifference, ...
        max(abs(double(sourceAction{1})-double(adaptedAction{1})),[],'all'));
end

actorNet = getModel(getActor(agent));
learnables = actorNet.Learnables;
isCorrection = startsWith(string(learnables.Layer),'correction_');
initialParameters = local_parameter_vector(learnables,isCorrection);
correctionParameterCount = numel(initialParameters);
[backboneFactorCount,correctionFactorCount] = local_learning_rate_counts(actorNet);
rawMask = string(learnables.Layer)=="correction_raw";
rawParameterL2 = norm(local_parameter_vector(learnables,rawMask),2);

initialization = struct('SourceControllerID',cfg.sourceControllerID, ...
    'ControllerID',cfg.controllerID, ...
    'InitialActionMaximumDifference',maximumDifference, ...
    'MaximumAllowedInitialActionDifference', ...
    cfg.maximumInitialActionDifference, ...
    'CorrectionParameterCount',correctionParameterCount, ...
    'InitialCorrectionOutputLayerParameterL2',rawParameterL2, ...
    'BackboneNonzeroLearnRateFactorCount',backboneFactorCount, ...
    'CorrectionNonzeroLearnRateFactorCount',correctionFactorCount, ...
    'PassInitialIdentity', ...
    maximumDifference<=cfg.maximumInitialActionDifference, ...
    'PassZeroInitializedOutput',rawParameterL2==0, ...
    'BackboneLearningRateIsZero',backboneFactorCount==0, ...
    'PassTrainableCorrection',correctionParameterCount>0 && ...
    correctionFactorCount>0);
initialization.Pass = initialization.PassInitialIdentity && initialization.PassZeroInitializedOutput && ...
    initialization.BackboneLearningRateIsZero && initialization.PassTrainableCorrection;
assert(initialization.Pass,'Unexpected initial residual actor parameters.');
end

function y = local_safe_atanh(x)
limit = 1-1e-6;
y = atanh(min(limit,max(-limit,x)));
end

function values = local_parameter_vector(learnables,mask)
selected = learnables.Value(mask);
values = zeros(sum(cellfun(@numel,selected)),1);
offset = 0;
for k = 1:numel(selected)
    value = extractdata(selected{k});
    count = numel(value);
    values(offset+(1:count)) = double(value(:));
    offset = offset+count;
end
end

function [backboneCount,correctionCount] = local_learning_rate_counts(net)
backboneCount = 0;
correctionCount = 0;
for k = 1:numel(net.Layers)
    layer = net.Layers(k);
    if isa(layer,'nnet.cnn.layer.FullyConnectedLayer')
        count = double(layer.WeightLearnRateFactor~=0) + ...
            double(layer.BiasLearnRateFactor~=0);
        if startsWith(string(layer.Name),'correction_')
            correctionCount = correctionCount+count;
        else
            backboneCount = backboneCount+count;
        end
    end
end
end
