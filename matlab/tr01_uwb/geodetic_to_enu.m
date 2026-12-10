function [e, n, u] = geodetic_to_enu(lat, lon, h, s)
%GEODETIC_TO_ENU  Exact WGS-84 geodetic -> ECEF -> local ENU about the origin in s.
[x, y, z]    = ecef(lat, lon, h, s);
[x0, y0, z0] = ecef(s.lat0, s.lon0, s.h0, s);
dx = x - x0; dy = y - y0; dz = z - z0;
sl = sind(s.lat0); cl = cosd(s.lat0); so = sind(s.lon0); co = cosd(s.lon0);
e = -so.*dx + co.*dy;
n = -sl.*co.*dx - sl.*so.*dy + cl.*dz;
u =  cl.*co.*dx + cl.*so.*dy + sl.*dz;
end

function [x, y, z] = ecef(lat, lon, h, s)
N = s.a ./ sqrt(1 - s.e2*sind(lat).^2);
x = (N + h).*cosd(lat).*cosd(lon);
y = (N + h).*cosd(lat).*sind(lon);
z = (N*(1 - s.e2) + h).*sind(lat);
end
