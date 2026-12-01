function [simIn,episodeInfo] = prepare_sac_tuning_episode_input( ...
    modelName,cfg,candidate,roadSeed,roadClass,speed_mps,massScale)

ms = cfg.ms*massScale;
[Ad,Bde] = local_discrete_plant(ms,cfg.mu,cfg.ks,cfg.cs,cfg.kt,cfg.Ts);
[t,zr,roadInfo] = generate_iso_road_training( ...
    roadClass,roadSeed,speed_mps,cfg.Ts,cfg.episodeDuration_s);

simIn = Simulink.SimulationInput(modelName);
simIn = simIn.setVariable('Ts_train',cfg.Ts,'Workspace',modelName);
simIn = simIn.setVariable('episodeDuration_s',cfg.episodeDuration_s,'Workspace',modelName);
simIn = simIn.setVariable('ms_train',ms,'Workspace',modelName);
simIn = simIn.setVariable('mu_train',cfg.mu,'Workspace',modelName);
simIn = simIn.setVariable('ks_train',cfg.ks,'Workspace',modelName);
simIn = simIn.setVariable('cs_train',cfg.cs,'Workspace',modelName);
simIn = simIn.setVariable('kt_train',cfg.kt,'Workspace',modelName);
simIn = simIn.setVariable('Fmax_train',cfg.Fmax,'Workspace',modelName);
simIn = simIn.setVariable('reward_scale_train',candidate.RewardScale, ...
    'Workspace',modelName);
simIn = simIn.setVariable('Ad_train',Ad,'Workspace',modelName);
simIn = simIn.setVariable('Bde_train',Bde,'Workspace',modelName);
simIn = simIn.setVariable('x0_train',zeros(4,1),'Workspace',modelName);
simIn = simIn.setVariable('zr_train_input',[t zr],'Workspace',modelName);
simIn = simIn.setModelParameter('StopTime',num2str(cfg.episodeDuration_s));

episodeInfo = struct('roadSeed',roadSeed,'roadClass',char(roadClass), ...
    'speed_mps',speed_mps,'massScale',massScale,'ms_kg',ms, ...
    'Ad',Ad,'Bde',Bde,'t',t,'zr',zr,'roadInfo',roadInfo, ...
    'rewardScale',candidate.RewardScale);
end

function [Ad,Bde] = local_discrete_plant(ms,mu,ks,cs,kt,Ts)
A = [0 1 0 0; -ks/ms -cs/ms ks/ms cs/ms; 0 0 0 1; ...
    ks/mu cs/mu -(ks+kt)/mu -cs/mu];
B = [0 0; 1/ms 0; 0 0; -1/mu kt/mu];
sysd = c2d(ss(A,B,eye(4),zeros(4,2)),Ts,'zoh');
Ad = sysd.A; Bde = sysd.B;
end
