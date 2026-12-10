// uwb_to_gps — TR-01 worked example and conversion-error check (eqs. 1.5–1.8).
#include "gnc/geodesy.hpp"
#include <cmath>
#include <cstdio>
#include <initializer_list>

int main() {
  using namespace gnc;
  const Geodetic origin{45.28728672, 5.93205857, 229.0};   // surveyed UWB origin
  const double psi = deg2rad(25.0);                         // UWB x-axis from true North

  // Worked example: one UWB fix through (1.5)-(1.6)
  const NED ned = uwb_to_ned(6.0, 3.0, -2.0, psi);
  const Geodetic g = ned_to_geodetic_spherical(ned, origin);
  std::printf("UWB fix (x, y, z)      = (6.00, 3.00, -2.00) m\n");
  std::printf("Rotated (dN, dE, dh)   = (%.3f, %.3f, %.2f) m\n", ned.n, ned.e, -ned.d);
  std::printf("GPS-format (lat, lon, h) = %.8f deg, %.8f deg, %.2f m\n\n", g.lat_deg, g.lon_deg, g.h_m);

  // (1.7) value of one degree at the origin latitude
  std::printf("1 deg latitude  = %.1f m\n", metres_per_degree_lat());
  std::printf("1 deg longitude = %.1f m\n", metres_per_degree_lon(origin.lat_deg));
  std::printf("1e-7 deg        = %.2f cm N-S, %.2f cm E-W\n\n",
              metres_per_degree_lat() * 1e-5, metres_per_degree_lon(origin.lat_deg) * 1e-5);

  // (1.8) WGS-84 radii of curvature at the origin
  const double lat0 = deg2rad(origin.lat_deg);
  std::printf("M = %.0f m, N = %.0f m\n\n", radius_meridian(lat0), radius_prime_vertical(lat0));

  // Fig. 1.2b: worst-case error of the spherical formula vs. exact WGS-84, over all headings
  std::printf("distance   spherical error   ellipsoidal (M, N) error\n");
  for (double r : {12.0, 50.0, 100.0, 200.0}) {
    double worst_s = 0, worst_e = 0;
    for (int k = 0; k < 360; ++k) {
      const double az = deg2rad(k), n = r * std::cos(az), e = r * std::sin(az);
      const Geodetic gs = ned_to_geodetic_spherical({n, e, 0}, origin);
      const Geodetic ge = ned_to_geodetic_ellipsoidal({n, e, 0}, origin);
      const ENU xs = geodetic_to_enu(gs, origin), xe = geodetic_to_enu(ge, origin);
      worst_s = std::fmax(worst_s, std::hypot(xs.e - e, xs.n - n));
      worst_e = std::fmax(worst_e, std::hypot(xe.e - e, xe.n - n));
    }
    std::printf("%6.0f m   %10.1f cm   %14.2f cm\n", r, worst_s * 100, worst_e * 100);
  }
  return 0;
}
