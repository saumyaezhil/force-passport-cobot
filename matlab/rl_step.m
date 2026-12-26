function [NextObs, Reward, IsDone, LoggedSignals] = rl_step(Action, LoggedSignals)
% Step function for rlFunctionEnv (one 50 ms step of the plant).
P = pull_params();
[s, NextObs, Reward, IsDone] = pull_step(LoggedSignals.State, double(Action), P);
LoggedSignals.State = s;
end
