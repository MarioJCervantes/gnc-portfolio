// geodesy.hpp — UWB frame to GPS-format conversion (TR-01, eqs. 1.5–1.8)
//
// Header-only and dependency-free (only <cmath>), so the same code compiles
// for a desktop test and for a microcontroller such as the Teensy 4.1.
//
// Reference implementation written for the portfolio. It reproduces the
// equations of TR-01; it is not a copy of the original DX1 firmware.
#pragma once
#include <cmath>
#include "constants.hpp"

namespace gnc {


constexpr double kWgs84A = 6378137.0;                 // equatorial radius a (m)
constexpr double kWgs84F = 1.0 / 298.257223563;       // flattening f
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);  // first eccentricity squared e^2

inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

struct Geodetic { double lat_deg, lon_deg, h_m; };
struct NED      { double n, e, d; };

// (1.5) Rotate a UWB fix (x along the anchor baseline, z down) into North/East/height.
inline NED uwb_to_ned(double x, double y, double z, double psi_rad) {
  const double c = std::cos(psi_rad), s = std::sin(psi_rad);
  return { x * c - y * s, x * s + y * c, z };
}

// (1.6) Spherical-Earth conversion used on the vehicle: metres -> degrees on radius R = a.
inline Geodetic ned_to_geodetic_spherical(const NED& p, const Geodetic& origin) {
  const double lat0 = deg2rad(origin.lat_deg);
  return { origin.lat_deg + rad2deg(p.n / kWgs84A),
           origin.lon_deg + rad2deg(p.e / (kWgs84A * std::cos(lat0))),
           origin.h_m - p.d };
}

// (1.8) WGS-84 radii of curvature at latitude phi: meridian M and prime vertical N.
inline double radius_meridian(double lat_rad) {
  const double s = std::sin(lat_rad);
  return kWgs84A * (1.0 - kWgs84E2) / std::pow(1.0 - kWgs84E2 * s * s, 1.5);
}
inline double radius_prime_vertical(double lat_rad) {
  const double s = std::sin(lat_rad);
  return kWgs84A / std::sqrt(1.0 - kWgs84E2 * s * s);
}

// Improved conversion suggested in TR-01: replace R by M (latitude) and N cos(phi0) (longitude).
inline Geodetic ned_to_geodetic_ellipsoidal(const NED& p, const Geodetic& origin) {
  const double lat0 = deg2rad(origin.lat_deg);
  return { origin.lat_deg + rad2deg(p.n / radius_meridian(lat0)),
           origin.lon_deg + rad2deg(p.e / (radius_prime_vertical(lat0) * std::cos(lat0))),
           origin.h_m - p.d };
}

// Exact reference: geodetic -> ECEF -> local East-North-Up about the origin.
struct ECEF { double x, y, z; };
inline ECEF geodetic_to_ecef(const Geodetic& g) {
  const double la = deg2rad(g.lat_deg), lo = deg2rad(g.lon_deg);
  const double N = radius_prime_vertical(la);
  return { (N + g.h_m) * std::cos(la) * std::cos(lo),
           (N + g.h_m) * std::cos(la) * std::sin(lo),
           (N * (1.0 - kWgs84E2) + g.h_m) * std::sin(la) };
}
struct ENU { double e, n, u; };
inline ENU geodetic_to_enu(const Geodetic& g, const Geodetic& origin) {
  const ECEF p = geodetic_to_ecef(g), o = geodetic_to_ecef(origin);
  const double dx = p.x - o.x, dy = p.y - o.y, dz = p.z - o.z;
  const double la = deg2rad(origin.lat_deg), lo = deg2rad(origin.lon_deg);
  const double sl = std::sin(la), cl = std::cos(la), so = std::sin(lo), co = std::cos(lo);
  return { -so * dx + co * dy,
           -sl * co * dx - sl * so * dy + cl * dz,
            cl * co * dx + cl * so * dy + sl * dz };
}

// (1.7) What one degree is worth at the origin latitude, on the spherical model.
inline double metres_per_degree_lat()                { return kPi * kWgs84A / 180.0; }
inline double metres_per_degree_lon(double lat_deg) { return kPi * kWgs84A / 180.0 * std::cos(deg2rad(lat_deg)); }

}  // namespace gnc
