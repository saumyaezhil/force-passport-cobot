function [s, obs] = pull_reset(limitMode, seed, cv, noiseScale, keepStream)
% Start a new removal attempt. The seed fixes the joint, so fixed and passport runs see the same joints.
if nargin < 3, cv = 0.30; end
if nargin < 4, noiseScale = 1.0; end
if nargin < 5, keepStream = false; end   % true: draw the joint from the seed but leave the global random stream untouched (for RL exploration)
P = pull_params();
saved = rng; rng(seed);
s.j = pull_sample_joint(cv);
if keepStream, rng(saved); end
s.mode = limitMode; s.noiseScale = noiseScale;
if strcmp(limitMode, 'passport')
    s.limit = min(P.margin*P.ratio*s.j.asm, P.cap);
else
    s.limit = min(P.fixed, P.cap);
end
s.damage = P.damageFactor*s.j.tight;
s.x = 0; s.v = 0; s.Fc = 0; s.Fa = 0; s.Fprev = 0; s.tilt = 0;
s.broken = false; s.k = 0; s.peak = 0; s.wig = 0; s.lastw = 0;
obs = pull_obs(s, P);
end
