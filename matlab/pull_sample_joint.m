function j = pull_sample_joint(cv, pSeized)
% One random joint: tightness T, recorded assembly force a, true removal force r, seized flag.
if nargin < 1, cv = 0.30; end
if nargin < 2, pSeized = 0.15; end
P = pull_params();
j.tight = 20*exp(randn*sqrt(log(1+cv^2)));
br = 1.2 + 0.08*randn;
j.asm = j.tight + P.noise*randn;
j.rem = j.tight*br;
j.seized = rand < pSeized;
if j.seized, j.rem = j.rem*(1.3 + 1.7*rand); end
end
