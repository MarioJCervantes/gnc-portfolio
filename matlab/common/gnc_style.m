function gnc_style()
%GNC_STYLE  MATLAB-style engineering defaults used for every portfolio figure.
%   Boxed axes, inward ticks, light grid, white background. Works in MATLAB
%   R2019b+ and GNU Octave 8+.
set(groot, 'defaultFigureColor', 'w');
set(groot, 'defaultAxesBox', 'on');
set(groot, 'defaultAxesTickDir', 'in');
set(groot, 'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on');
set(groot, 'defaultAxesFontSize', 10);
set(groot, 'defaultLineLineWidth', 1.3);
set(groot, 'defaultAxesColorOrder', [0 0.447 0.741; 0.850 0.325 0.098; 0.929 0.694 0.125; ...
                                      0.494 0.184 0.556; 0.466 0.674 0.188]);
end
