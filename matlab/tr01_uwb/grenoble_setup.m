function s = grenoble_setup()
%GRENOBLE_SETUP  Surveyed UWB layout and origin of the Grenoble hangar (TR-01).
%   Anchors in the UWB frame, metres: x along the 12 m baseline, z pointing down.
s.anchors = [ 0    0   -1.19;    % 0x6050
              0    0   -6.48;    % 0x603E
             12    0   -5.40;    % 0x6058
             12    0   -1.19;    % 0x6016
              9  5.2   -3.28;    % 0x6036
              3  5.2   -5.40;    % 0x604F
              3  5.2   -2.24];   % 0x602F
s.names   = {'0x6050','0x603E','0x6058','0x6016','0x6036','0x604F','0x602F'};
s.psi     = deg2rad(25);          % UWB x-axis from true North
s.lat0    = 45.28728672;          % surveyed origin (deg)
s.lon0    = 5.93205857;
s.h0      = 229;                  % m
s.a       = 6378137;              % WGS-84 equatorial radius (m)
s.f       = 1/298.257223563;
s.e2      = s.f*(2 - s.f);
end
