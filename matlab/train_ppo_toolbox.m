% PPO with MATLAB's Reinforcement Learning Toolbox (R2021b or later) on the same pull-out plant.
% Needs: Reinforcement Learning Toolbox and Deep Learning Toolbox. NOT run by me - start with a small MaxEpisodes.
limitMode = 'passport';
obsInfo = rlNumericSpec([11 1]);
actInfo = rlFiniteSetSpec(1:7);
env = rlFunctionEnv(obsInfo, actInfo, @(a, ls) rl_step(a, ls), @() rl_reset(limitMode));
agent = rlPPOAgent(obsInfo, actInfo);                       % default actor and critic networks
opts = rlTrainingOptions('MaxEpisodes', 4000, 'MaxStepsPerEpisode', 160, ...
    'ScoreAveragingWindowLength', 50, 'StopTrainingCriteria', 'AverageReward', 'StopTrainingValue', 11, ...
    'Plots', 'training-progress');
stats = train(agent, env, opts);
save('ppo_pullout.mat', 'agent');
pol = @(obs) cell2mat(getAction(agent, {obs}));            % action index 1..7
eval_policy(pol, limitMode, 500);                           % same table columns as the paper
eval_policy(pol, limitMode, 500, 40000, 0.5);               % wider joint spread (stress test)
