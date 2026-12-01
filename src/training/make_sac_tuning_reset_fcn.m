function resetFcn = make_sac_tuning_reset_fcn(modelName,cfg,candidate,trainingSeed)

episodeCounter = 0;
resetFcn = @localReset;

    function simIn = localReset(simIn) %#ok<INUSD>
        episodeCounter = episodeCounter+1;
        episodeOffset = 0;
        if isfield(cfg,'trainingEpisodeOffset')
            episodeOffset = cfg.trainingEpisodeOffset;
        end
        globalEpisode = episodeOffset+episodeCounter;
        stream = RandStream('mt19937ar','Seed', ...
            trainingSeed+7919*globalEpisode);
        classIndex = randi(stream,numel(cfg.roadClasses));
        roadClass = cfg.roadClasses{classIndex};
        speed = cfg.speedRange_mps(1) + diff(cfg.speedRange_mps)*rand(stream);
        massScale = cfg.sprungMassScaleRange(1) + ...
            diff(cfg.sprungMassScaleRange)*rand(stream);
        roadSeed = trainingSeed*100000+globalEpisode;
        [simIn,~] = prepare_sac_tuning_episode_input( ...
            modelName,cfg,candidate,roadSeed,roadClass,speed,massScale);
    end
end
