function [InitialObservation, LoggedSignals] = rl_reset(limitMode)
% Reset function for rlFunctionEnv. Each episode draws a new joint.
persistent n
if isempty(n), n = 0; end
n = n + 1;
[s, InitialObservation] = pull_reset(limitMode, 500000 + n, 0.30, 1.0, true);
LoggedSignals.State = s;
end
