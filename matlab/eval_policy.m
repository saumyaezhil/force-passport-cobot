function T = eval_policy(net, limitMode, N, seed0, cv, noiseScale)
% Evaluate a trained network (greedy) on N held-out joints and print the same columns as the paper table.
if nargin < 3, N = 500; end
if nargin < 4, seed0 = 40000; end
if nargin < 5, cv = 0.30; end
if nargin < 6, noiseScale = 1.0; end
if isstruct(net), pol = @(o) greedy_(net, o); else, pol = net; end   % network struct, or a function handle obs -> action
R = cell(N,1);
for i = 1:N, R{i} = run_attempt(pol, limitMode, seed0+i, cv, noiseScale); end
sz = cellfun(@(x) x.seized, R); H = R(~sz); S = R(sz);
f = @(L,k) 100*mean(cellfun(@(x) x.(k), L));
ok = cellfun(@(x) x.success, H)==1; tt = cellfun(@(x) x.time, H(ok));
T = [f(H,'success') f(H,'violate') f(H,'damage') mean(tt) f(S,'damage') f(S,'success') f(S,'abort')];
fprintf('%s limit: H removed %.1f  H over limit %.1f  H damaged %.1f  H time %.2f s | S damaged %.1f  S removed %.1f  S aborted %.1f\n', limitMode, T);
end

function a = greedy_(net, obs)
[~, a] = max(net.W2*tanh(net.W1*obs + net.b1) + net.b2);
end
