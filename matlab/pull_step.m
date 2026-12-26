function [s, obs, r, done, info] = pull_step(s, a, P)
% One 50 ms step of the plant. a is an action index 1..7 (see P.actions).
dF = P.actions(a,1); kind = P.actions(a,2);
info = struct('success',0,'damage',0,'violate',0,'abort',0,'correctAbort',0,'timeout',0,'seized',s.j.seized);
s.k = s.k + 1;
w = double(kind == 1); s.lastw = w; s.wig = s.wig + w;
if kind == 2                                  % abort: correct if the joint was hopeless
    hopeless = s.j.rem*0.65 > s.limit*0.98;
    info.abort = 1; info.correctAbort = double(hopeless);
    if hopeless, r = 4; else, r = -3; end
    obs = pull_obs(s, P); done = true; info = fin(info, s, P); return
end
s.Fc = min(max(s.Fc + dF, 0), 60);            % commanded force
if dF >= 3, s.tilt = s.tilt + 0.08; end       % pulling hard tilts the part
s.tilt = min(max(s.tilt - 0.02 - 0.10*w, 0), 1);  % wiggling straightens it
s.Fprev = s.Fa;
s.Fa = s.Fa + 0.5*(s.Fc - s.Fa);              % applied force follows the command with a lag
s.peak = max(s.peak, s.Fa);
thr = s.j.rem*(1 + 0.6*s.tilt)*(1 - 0.35*w);  % force needed to move the part
if s.broken, thr = thr*0.55; end              % kinetic friction after break-away
r = -0.02;
if s.Fa >= thr, s.broken = true; end
if s.broken && s.Fa >= thr, s.v = (s.Fa - thr)/0.5; else, s.v = 0; end
dx = s.v*P.dt; s.x = s.x + dx; r = r + 0.5*dx;
done = false;
if s.Fa > s.damage, r = r - 15; info.damage = 1; done = true; end
if s.Fa > s.limit,  r = r - 8;  info.violate = 1; done = true; end
if ~done && s.x >= P.travel, r = r + 10; info.success = 1; done = true; end
if ~done && s.k >= P.horizon, r = r - 3; done = true; info.timeout = 1; end
obs = pull_obs(s, P);
info = fin(info, s, P);
end

function info = fin(info, s, P)
info.peak = s.peak; info.peakRatio = s.peak/s.limit; info.time = s.k*P.dt; info.wiggles = s.wig;
end
