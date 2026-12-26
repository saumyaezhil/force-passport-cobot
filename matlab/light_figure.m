function light_figure(fig)
% White background and black text so the saved figure suits a paper (MATLAB's dark theme saves a black figure).
if nargin < 1, fig = gcf; end
try, theme(fig, 'light'); catch, end
set(fig, 'Color', 'w');
for a = findall(fig, 'Type', 'axes')'
    set(a, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
    set(get(a,'Title'), 'Color', 'k'); set(get(a,'XLabel'), 'Color', 'k'); set(get(a,'YLabel'), 'Color', 'k');
end
end
