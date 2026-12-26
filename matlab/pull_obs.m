function obs = pull_obs(s, P)
% 11 observations, all scaled to roughly [0,1]. The controller only sees the NOISY force.
meas = s.Fa + P.noise*s.noiseScale*randn;
if strcmp(s.mode, 'passport'), asm = s.j.asm/50; else, asm = 0; end
obs = [meas/50; s.Fc/50; s.limit/50; (s.limit-meas)/50; asm; s.x/P.travel; s.v/20; ...
       s.tilt; (s.Fa-s.Fprev)/5; s.lastw; s.k/P.horizon];
end
