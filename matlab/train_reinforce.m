% Imitation + policy gradient in plain MATLAB (no toolbox).
%   stage 1: behaviour cloning of the rule-based 'wiggle' expert (imitation learning)
%   stage 2: REINFORCE with a mean baseline fine-tunes the network on the task reward (reinforcement learning)
% A 11-32-7 tanh network; the 11 inputs and 7 actions are defined in pull_obs.m and pull_params.m.
function net = train_reinforce(limitMode, nIter, batch, seed, nBC)
if nargin < 1, limitMode = 'passport'; end
if nargin < 2, nIter = 500; end
if nargin < 3, batch = 32; end
if nargin < 4, seed = 1; end
if nargin < 5, nBC = 300; end
P = pull_params(); rng(seed);
nh = 32; ni = 11; na = 7;
net.W1 = 0.3*randn(nh,ni); net.b1 = zeros(nh,1); net.W2 = 0.1*randn(na,nh); net.b2 = zeros(na,1);
st = [];
% ---- stage 1: expert demonstrations and supervised learning
O = []; A = [];
for e = 1:nBC
    [s, obs] = pull_reset(limitMode, 200000 + e + 1000*seed); done = false;
    while ~done
        a = pull_policy('wiggle', s); O(:,end+1) = obs; A(end+1) = a;
        [s, obs, ~, done] = pull_step(s, a, P);
    end
end
for ep = 1:300, [net, st] = net_update(net, st, O, A, ones(1,numel(A)), 3e-3); end
fprintf('behaviour cloning: %d expert steps\n', numel(A));
% ---- stage 2: policy gradient
st = []; hist = zeros(nIter,2);
for it = 1:nIter
    O = []; A = []; G = []; ok = zeros(batch,1);
    for e = 1:batch
        [s, obs] = pull_reset(limitMode, 300000 + (it-1)*batch + e + 1000*seed);
        rs = []; os = []; as = []; done = false;
        while ~done
            p = softmax_(net, obs);
            a = find(rand < cumsum(p), 1); if isempty(a), a = numel(p); end
            os(:,end+1) = obs; as(end+1) = a;
            [s, obs, r, done, info] = pull_step(s, a, P);
            rs(end+1) = r;
        end
        g = flipud(cumsum(flipud(rs(:))));
        O = [O os]; A = [A as]; G = [G; g]; ok(e) = info.success;
    end
    adv = (G - mean(G))/(std(G) + 1e-8);
    [net, st] = net_update(net, st, O, A, adv, 5e-4);
    hist(it,:) = [mean(ok), mean(G)];
    if mod(it,25) == 0, fprintf('iter %d  success %.2f  mean return-to-go %.2f\n', it, hist(it,1), hist(it,2)); end
end
net.hist = hist;
end

function p = softmax_(net, obs)
z = net.W2*tanh(net.W1*obs + net.b1) + net.b2; z = z - max(z); p = exp(z)/sum(exp(z));
end
