function v = pctl(x, q)
% Percentile with linear interpolation (so the Statistics Toolbox is not needed).
x = sort(x(:)); n = numel(x);
pos = q*(n-1) + 1; lo = floor(pos); hi = min(lo+1, n);
v = x(lo) + (pos-lo)*(x(hi)-x(lo));
end
