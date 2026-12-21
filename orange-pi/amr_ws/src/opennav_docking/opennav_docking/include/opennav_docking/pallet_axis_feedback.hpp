// SPDX-License-Identifier: Apache-2.0
#ifndef OPENNAV_DOCKING__PALLET_AXIS_FEEDBACK_HPP_
#define OPENNAV_DOCKING__PALLET_AXIS_FEEDBACK_HPP_
#include <algorithm>
#include <cmath>
#include <optional>

namespace opennav_docking::pallet_axis
{
enum class Phase { ALIGN, RETREAT, INSERT, REAR };
struct Config {
  double stand, align_gap, retreat, front_edge, align_v, insert_v, reverse_v;
  double align_w, insert_w, heading_k, lateral_k, lookahead, entry_lateral, entry_yaw;
  double lateral_tol;
  double hold_heading_k{0.65};
  double hold_w{0.035};
  double goal_min_v{0.010};
  double body_half_width{0.139};
  double opening_half_width{0.180};
};
struct Command { Phase phase; double v{0.0}; double w{0.0}; };
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
struct Axis { double x, y, yaw; };
inline Axis blendLateral(const Axis & prior, const Axis & measured, double alpha)
{
  const double a = std::clamp(alpha, 0.0, 1.0);
  // The rear chord is not a reliable heading observation. Project onto
  // the last FRONT normal, retaining heading and longitudinal reference.
  const double sn = std::sin(prior.yaw), c = std::cos(prior.yaw);
  const double d = -sn*(measured.x-prior.x)+c*(measured.y-prior.y);
  return {prior.x-a*sn*d, prior.y+a*c*d, prior.yaw};
}
inline double bound(double v, double limit) { return std::clamp(v, -limit, limit); }
inline bool finite(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}
inline bool entryAligned(double lateral, double heading, const Config & c)
{
  return std::abs(lateral) <= c.entry_lateral && std::abs(heading) <= c.entry_yaw;
}
inline double nearEntry(const Config & c) { return c.front_edge + 0.02; }
// Signed distance from the LiDAR origin to the LOCKED front-foot plane.
// Base x is forward; the LiDAR is mounted at +lidar_forward on that axis.
inline double lidarFrontPlaneGap(double along, double heading, double lidar_forward)
{
  return along - lidar_forward * std::cos(heading);
}
inline bool rearAllowed(Phase phase, double along, double heading, double lidar_forward)
{
  return (phase == Phase::INSERT || phase == Phase::REAR) &&
    finite(along, heading, lidar_forward) &&
    lidarFrontPlaneGap(along, heading, lidar_forward) < 0.0;
}
// Conservative transverse envelope of the existing narrow chassis.
// Keep the existing entry_lateral reserve rather than invent a new margin.
inline bool entryFits(double lateral, double heading, const Config & c)
{
  const double occupied = std::abs(lateral) + c.body_half_width*std::abs(std::cos(heading)) +
    c.front_edge*std::abs(std::sin(heading));
  return occupied <= c.opening_half_width-c.entry_lateral;
}
template<typename IsClear>
std::optional<double> chooseExteriorCorrection(
  double along, double lateral, double heading, double v, double nominal_w,
  double min_w, double max_w, double horizon, const Config & c, IsClear && is_clear)
{
  if (!finite(along, lateral, heading) || !finite(v, nominal_w, horizon) ||
    !finite(min_w, max_w, c.align_v) || !finite(c.front_edge, c.body_half_width, c.opening_half_width) ||
    !std::isfinite(c.entry_lateral) || c.front_edge <= 0.0 || c.body_half_width <= 0.0 ||
    c.entry_lateral < 0.0 || c.opening_half_width <= c.entry_lateral ||
    along <= nearEntry(c) || v <= 0.0 || v > c.align_v || horizon <= 0.0 || horizon > 3.0 ||
    !std::isfinite(c.align_w) || min_w < -c.align_w || max_w > c.align_w ||
    min_w > nominal_w || nominal_w > max_w || std::cos(heading) <= 0.0 ||
    !entryFits(lateral, heading, c))
  {
    return std::nullopt;
  }
  const auto error = [&](double y, double h) {
      return std::abs(y) + c.front_edge * std::abs(wrap(h));
    };
  double best_error = error(lateral, heading);
  std::optional<double> best;
  const auto steps = static_cast<unsigned int>(std::ceil(horizon / 0.05));
  const double dt = horizon / steps;
  const double alternatives[] = {std::clamp(0.0, min_w, max_w), min_w, max_w};
  for (double w : alternatives) {
    if (std::abs(w - nominal_w) < 1e-9) {
      continue;
    }
    double y = lateral;
    double h = heading;
    bool fits = true;
    for (unsigned int i = 0; i < steps; ++i) {
      // The robot's heading relative to the pallet axis is -h.
      y -= v * std::sin(h - 0.5 * w * dt) * dt;
      h -= w * dt;
      if (!entryFits(y, h, c) || std::cos(h) <= 0.0) {
        fits = false;
        break;
      }
    }
    const double projected_error = error(y, h);
    if (fits && projected_error + 1e-6 < best_error && is_clear(w)) {
      best_error = projected_error;
      best = w;
    }
  }
  return best;
}
inline bool needsRecovery(double along, double lateral, double heading, const Config & c)
{
  return along <= nearEntry(c) && along > 0.0 && !entryFits(lateral, heading, c);
}
// Positive along: front plane ahead. Positive lateral: robot left of axis.
// Positive heading: pallet yaw minus robot yaw. LOS changes sign for reverse.
// Lookahead shrinks smoothly near entry, but never towards zero.
inline double alignmentLookahead(double along, const Config & c)
{
  return std::clamp(along-c.front_edge, 0.5*c.lookahead, c.lookahead);
}
inline double losSteering(double lateral, double heading, double lookahead,
  double kh, double kl, double direction, double limit)
{
  const double cross = std::atan2(lateral, lookahead);
  return bound(kh*wrap(heading - direction*(kl/kh)*cross), limit);
}
inline double retreatTarget(double along, const Config & c)
{
  // Bounded retreat from the actual trigger position, not from the old
  // stand-off. It clears the opening while leaving room for exterior LOS.
  return along + c.retreat;
}
inline Command recover(double along, double lateral, double heading,
  double target, const Config & c)
{
  Command out{Phase::RETREAT};
  if (!finite(along,lateral,heading) || !std::isfinite(target)) return out;
  if (along >= target) return {Phase::ALIGN, 0.0, 0.0};
  out.v = -c.reverse_v;
  // Clear the entrance first; no turning in the narrow opening. Then reverse
  // LOS converges towards the same line (cross-track term changes sign).
  if (along > nearEntry(c)) {
    out.w = losSteering(lateral, heading, c.lookahead, c.heading_k,
      c.lateral_k, -1.0, std::min(c.align_w,c.insert_w));
  }
  return out;
}
inline double insideSteering(double lateral, double heading, double v, const Config & c)
{
  // Continuous low-authority LOS on the sensor-corrected line. 2/3 of the exterior
  // lookahead (0.20 m at the default) gives effective lateral gain kh/L.
  const double L = (2.0/3.0)*c.lookahead;
  return losSteering(lateral, heading, L, c.hold_heading_k, c.hold_heading_k,
    v < 0.0 ? -1.0 : 1.0, c.hold_w);
}
inline Command front(double along, double lateral, double heading, Phase phase, const Config & c)
{
  Command out{phase};
  if (!finite(along,lateral,heading)) return out;
  if (phase == Phase::RETREAT) return out;  // recover() requires a latched target.
  if (phase == Phase::INSERT || phase == Phase::REAR) {
    return {phase, c.insert_v, insideSteering(lateral,heading,c.insert_v,c)};
  }
  // Preserve full exterior LOS authority until the final approach.
  // Tight alignment is an optimization, not a mandatory 1-degree gate.
  if (along <= std::min(c.stand,c.align_gap) && entryFits(lateral,heading,c) &&
    (entryAligned(lateral,heading,c) || along <= nearEntry(c))) {
    return {Phase::INSERT,c.insert_v,insideSteering(lateral,heading,c.insert_v,c)};
  }
  // Only a projected lack of clearance near the opening triggers retreat.
  if (needsRecovery(along,lateral,heading,c)) return {Phase::RETREAT,0.0,0.0};
  const double L = alignmentLookahead(along,c);
  const double cross = std::atan2(lateral,L);
  const double e = wrap(heading-cross);
  out.w = losSteering(lateral,heading,L,c.heading_k,c.lateral_k,1.0,c.align_w);
  const double scale = along > c.align_gap ?
    std::clamp(std::sqrt((along-c.align_gap)/c.lookahead),0.25,1.0) : 1.0;
  out.v = (along > c.align_gap ? c.align_v*scale : std::min(c.align_v,c.insert_v)) *
    std::max(0.0,std::cos(e));
  return out;
}
// Progress is controlled independently by rear-plane distance. No in-place
// terminal turn or reverse depth correction; both velocities zero at target.
inline Command straight(double remaining, double lateral, double heading, double gap_tol,
  Phase phase, const Config & c)
{
  Command out{phase};
  if (!finite(remaining,lateral,heading) || remaining <= gap_tol) return out;
  const double floor = std::min(c.insert_v,c.goal_min_v);
  out.v = std::min(c.insert_v,std::max(floor,0.70*remaining));
  out.w = insideSteering(lateral,heading,out.v,c);
  return out;
}
inline Command rear(double remaining, double lateral, double heading, double /*raw_yaw*/,
  double gap_tol, double /*yaw_tol*/, const Config & c)
{
  return straight(remaining,lateral,heading,gap_tol,Phase::REAR,c);
}
}  // namespace opennav_docking::pallet_axis
#endif  // OPENNAV_DOCKING__PALLET_AXIS_FEEDBACK_HPP_
