%RUN_ALL  Regenerate every portfolio figure and printed check. Works in MATLAB and GNU Octave.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'common'), fullfile(here, 'tr01_uwb'), fullfile(here, 'tr02_hexarotor'), ...
        fullfile(here, 'tr03_dx1mini'), fullfile(here, 'tr05_uuv'));
if exist('OCTAVE_VERSION', 'builtin')
    graphics_toolkit('gnuplot'); set(0, 'defaultfigurevisible', 'off');
end
scripts = {'worked_example', 'fig1_2_anchor_geometry', 'fig1_3_dop_maps', 'fig1_2b_conversion_error', ...
           'fig1_4b_angle_estimator', 'allocation_analysis', 'run_hexarotor_asmc', ...
           'demo_score_synthetic', 'run_uuv_depth_heading'};
for k = 1:numel(scripts)
    fprintf('\n== %s ==\n', scripts{k});
    run_isolated(scripts{k}); close all
end

