% Fixed limit against passport limit with rule-based controllers (500 joints, 15% seized).
% Reproduces the heuristic rows of Table VII and draws the force traces.
N = 500; seed0 = 40000;
ctrls = {'ramp','wiggle'}; modes = {'fixed','passport'};
fprintf('%-26s %9s %9s %9s %8s %9s %9s %9s\n','controller','H removed','H overlim','H damaged','H time','S damaged','S removed','S aborted');
for c = 1:2
    for m = 1:2
        R = cell(N,1);
        for i = 1:N, R{i} = run_attempt(ctrls{c}, modes{m}, seed0+i); end
        sz = cellfun(@(x) x.seized, R); H = R(~sz); S = R(sz);
        f = @(L,k) 100*mean(cellfun(@(x) x.(k), L));
        okT = cellfun(@(x) x.time, H(cellfun(@(x) x.success, H)==1));
        fprintf('%-26s %9.1f %9.1f %9.1f %8.2f %9.1f %9.1f %9.1f\n', [ctrls{c} ', ' modes{m} ' limit'], ...
            f(H,'success'), f(H,'violate'), f(H,'damage'), mean(okT), f(S,'damage'), f(S,'success'), f(S,'abort'));
    end
end
% force traces: first healthy and first seized joint in the test set
rng(seed0+1); idx = [0 0];
for i = 1:N
    rng(seed0+i); j = pull_sample_joint();
    if ~j.seized && idx(1)==0, idx(1) = i; end
    if j.seized && idx(2)==0, idx(2) = i; end
end
figure('Position',[100 100 900 600]); t = {'Healthy joint','Seized joint'};
for k = 1:2
    for m = 1:2
        [info, tr] = run_attempt('wiggle', modes{m}, seed0+idx(k));
        subplot(2,2,(k-1)*2+m); plot(tr(:,1), tr(:,2), 'b-', 'LineWidth',1.5); hold on
        plot(tr(:,1), tr(:,5), 'r--'); plot(xlim, [info.rem info.rem], 'k:'); ylabel('Force (N)'); xlabel('Time (s)');
        title(sprintf('%s, %s limit', t{k}, modes{m})); legend('applied force','limit','removal force','Location','southeast');
    end
end
light_figure; print('-dpng','fig_force_traces.png');
