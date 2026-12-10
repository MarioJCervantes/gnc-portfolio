function save_figure(fig, name)
%SAVE_FIGURE  Save a figure as PNG (and PDF in MATLAB) into ../figures.
here = fileparts(mfilename('fullpath'));
out = fullfile(here, '..', 'figures');
if ~exist(out, 'dir'), mkdir(out); end
print(fig, fullfile(out, [name '.png']), '-dpng', '-r150');
if ~exist('OCTAVE_VERSION', 'builtin')
    print(fig, fullfile(out, [name '.pdf']), '-dpdf', '-bestfit');
end
fprintf('saved figures/%s.png\n', name);
end
