function c = gnc_parula(n)
%GNC_PARULA  The parula colormap, with a fallback for GNU Octave.
if nargin < 1, n = 64; end
if exist('parula', 'file') || exist('parula', 'builtin')
    c = parula(n); return
end
k = [0.2422 0.1504 0.6603; 0.2803 0.2782 0.9221; 0.2440 0.4358 0.9988; 0.1540 0.5902 0.9218;
     0.0297 0.7082 0.8163; 0.1938 0.7758 0.6251; 0.5044 0.7993 0.3480; 0.8634 0.7406 0.1596;
     0.9892 0.8136 0.1885; 0.9763 0.9831 0.0538];
c = interp1(linspace(0, 1, size(k, 1)), k, linspace(0, 1, n));
end
