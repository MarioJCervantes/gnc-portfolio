function [lat, lon, h, dN, dE] = uwb_to_geodetic(x, y, z, s)
%UWB_TO_GEODETIC  Firmware conversion of a UWB fix to GPS format, eqs. (1.5)-(1.6).
%   [lat, lon, h] = uwb_to_geodetic(x, y, z, s) with s from grenoble_setup.
dN = x.*cos(s.psi) - y.*sin(s.psi);                 % (1.5)
dE = x.*sin(s.psi) + y.*cos(s.psi);
lat = s.lat0 + rad2deg(dN ./ s.a);                  % (1.6) spherical Earth, radius a
lon = s.lon0 + rad2deg(dE ./ (s.a*cosd(s.lat0)));
h   = s.h0 - z;
end
