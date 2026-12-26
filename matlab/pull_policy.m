function a = pull_policy(kind, s)
% Rule-based controllers. They read the true force s.Fa (like the Python baselines).
%   'ramp'   : +1 N per step, hold once the part moves, abort at 93% of the limit
%   'wiggle' : as 'ramp' but wiggles from 72% of the limit
F = s.Fa;
if s.x > 0.05, a = 2; return, end            % moving: hold
if F >= 0.93*s.limit, a = 7; return, end     % too close to the limit: abort
if strcmp(kind, 'wiggle') && F >= 0.72*s.limit, a = 6; return, end   % wiggle + 1 N
a = 3;                                       % +1 N
end
