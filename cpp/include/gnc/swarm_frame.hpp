// swarm_frame.hpp — per-drone frame offset into a shared RTK-anchored frame (TR-04, eqs. 4.1–4.2)
//
// Reference implementation written for the portfolio.
#pragma once
#include "geodesy.hpp"
#include <cmath>
#include <optional>
#include <vector>

namespace gnc {

struct Vec3 { double x, y, z; };

// (4.1) Average of [ENU(p_GNSS, p0) - p_local] over N samples taken while the drone is stationary.
// Returns no value if the samples spread by more than max_spread metres (the offset is rejected).
inline std::optional<Vec3> frame_offset(const std::vector<Geodetic>& gnss, const std::vector<Vec3>& local,
                                        const Geodetic& rtk_base, double max_spread = 1.0) {
  const size_t n = std::min(gnss.size(), local.size());
  if (n == 0) return std::nullopt;
  std::vector<Vec3> d(n);
  Vec3 m{0, 0, 0};
  for (size_t j = 0; j < n; ++j) {
    const ENU e = geodetic_to_enu(gnss[j], rtk_base);
    d[j] = {e.e - local[j].x, e.n - local[j].y, e.u - local[j].z};
    m.x += d[j].x / n; m.y += d[j].y / n; m.z += d[j].z / n;
  }
  for (const auto& v : d)
    if (std::hypot(v.x - m.x, v.y - m.y, v.z - m.z) > max_spread) return std::nullopt;
  return m;
}

// (4.2) Position of drone k in the shared swarm frame.
inline Vec3 to_swarm_frame(const Vec3& p_local, const Vec3& offset) {
  return {p_local.x + offset.x, p_local.y + offset.y, p_local.z + offset.z};
}

}  // namespace gnc
