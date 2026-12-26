function P = pull_params()
% Constants of the one-axis pull-out plant (Sec. V of the paper) and the passport calibration.
persistent Pc
if ~isempty(Pc), P = Pc; return; end
P.dt = 0.05;          % control step (s)
P.horizon = 160;      % steps per attempt (8 s)
P.travel = 6.0;       % displacement that counts as removed (mm)
P.cap = 50;           % hard force cap (N)
P.noise = 0.5;        % force sensor noise (N)
P.damageFactor = 2.2; % damage force = 2.2 x joint tightness
P.actions = [-4 0; 0 0; 1 0; 3 0; 0 1; 1 1; 0 2];  % [force change (N), kind: 0 none, 1 wiggle, 2 abort]
saved = rng;
rng(12345);
n = 4000;
t  = 20*exp(randn(n,1)*sqrt(log(1+0.3^2)));
br = 1.2 + 0.08*randn(n,1);
a  = t + P.noise*randn(n,1);
r  = t.*br + P.noise*randn(n,1);
P.ratio  = (a'*r)/(a'*a);              % removal / assembly force ratio, least squares
P.margin = pctl(r./(P.ratio*a), 0.99); % 99th percentile safety margin
P.fixed  = pctl(r, 0.99);              % fixed limit from the population
rng(saved);
Pc = P;
end
