function [info, tr] = run_attempt(policy, limitMode, seed, cv, noiseScale)
% Run one removal attempt. policy: a name for pull_policy, or a function handle @(obs) -> action index.
if nargin < 4, cv = 0.30; end
if nargin < 5, noiseScale = 1.0; end
P = pull_params();
[s, obs] = pull_reset(limitMode, seed, cv, noiseScale);
tr = zeros(P.horizon, 5); n = 0; done = false;   % time, applied force, command, displacement, limit
while ~done
    if ischar(policy), a = pull_policy(policy, s); else, a = policy(obs); end
    [s, obs, ~, done, info] = pull_step(s, a, P);
    n = n + 1; tr(n,:) = [s.k*P.dt, s.Fa, s.Fc, s.x, s.limit];
end
tr = tr(1:n,:);
info.rem = s.j.rem; info.tight = s.j.tight; info.asm = s.j.asm;
end
