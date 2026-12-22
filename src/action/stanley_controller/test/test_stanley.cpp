// Unit tests for the Stanley control law (no ROS graph needed)

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <catch2/catch_all.hpp>

#include "stanley.hpp"

using Catch::Approx;

namespace
{

geometry_msgs::msg::PoseStamped pose_at(double x, double y, double speed)
{
  geometry_msgs::msg::PoseStamped p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.position.z = speed;  // the global planner stores the raceline speed in z
  return p;
}

// A straight path from the origin along `heading`, `count` points `spacing` apart
nav_msgs::msg::Path straight_path(double heading = 0.0, double spacing = 0.2, int count = 50, double speed = 2.0)
{
  nav_msgs::msg::Path path;
  for (int i = 0; i < count; ++i) {
    path.poses.push_back(pose_at(i * spacing * std::cos(heading), i * spacing * std::sin(heading), speed));
  }
  return path;
}

// A counter-clockwise circle; the last point repeats the first, like a closed raceline
nav_msgs::msg::Path closed_circle(double radius = 5.0, int count = 100)
{
  nav_msgs::msg::Path path;
  for (int i = 0; i <= count; ++i) {
    const double a = 2 * M_PI * (i % count) / count;
    path.poses.push_back(pose_at(radius * std::cos(a), radius * std::sin(a), 2.0));
  }
  return path;
}

stanley::Params params()
{
  stanley::Params p;
  p.k_h = 0.75;
  p.k_e = 0.2;
  p.k_soft = 0.5;
  p.max_steering_angle = 0.52;
  p.wheelbase = 0.324;
  p.speed_limit_active = true;
  p.speed_limit = 5.0;
  p.speed_lookahead_s = 0.0;
  return p;
}

stanley::State state(double x, double y, double yaw, double speed = 2.0)
{
  return stanley::State{x, y, yaw, speed};
}

// What the node's search finds: the waypoint closest to the front axle
size_t closest(const nav_msgs::msg::Path & path, const stanley::State & s, const stanley::Params & p)
{
  double fx, fy;
  stanley::front_axle(s, p.wheelbase, fx, fy);
  size_t best = 0;
  double best_d = std::numeric_limits<double>::max();
  for (size_t i = 0; i < path.poses.size(); ++i) {
    const double d = std::hypot(path.poses[i].pose.position.x - fx, path.poses[i].pose.position.y - fy);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

stanley::Result run(const nav_msgs::msg::Path & path, const stanley::State & s, const stanley::Params & p = params())
{
  return stanley::compute(s, path, closest(path, s, p), p);
}

}  // namespace

TEST_CASE("on the line and facing along it: no steering", "[stanley]")
{
  const auto r = run(straight_path(), state(1.0, 0.0, 0.0));
  REQUIRE(r.cte == Approx(0.0).margin(1e-9));
  REQUIRE(r.heading_error == Approx(0.0).margin(1e-9));
  REQUIRE(r.steering == Approx(0.0).margin(1e-9));
  REQUIRE(r.speed == Approx(2.0));
}

TEST_CASE("angles wrap to [-pi, pi]", "[stanley]")
{
  REQUIRE(stanley::wrap_angle(3 * M_PI / 2) == Approx(-M_PI / 2));
  REQUIRE(stanley::wrap_angle(-3 * M_PI / 2) == Approx(M_PI / 2));
  REQUIRE(stanley::wrap_angle(M_PI / 4) == Approx(M_PI / 4));
  REQUIRE(stanley::wrap_angle(5 * M_PI) == Approx(M_PI).margin(1e-9));

  // path heading -179 deg, car yaw +179 deg: a 2 deg error, not -358 deg
  const double deg = M_PI / 180.0;
  const auto path = straight_path(-179 * deg);
  const auto r = run(path, state(path.poses[10].pose.position.x, path.poses[10].pose.position.y, 179 * deg));
  REQUIRE(r.heading_error == Approx(2 * deg).margin(1e-9));
  REQUIRE(std::abs(r.steering) < 0.1);
}

TEST_CASE("cross-track error sign: right of the path steers left", "[stanley]")
{
  const auto path = straight_path();  // along +x, so +y is left

  const auto right = run(path, state(2.0, -0.5, 0.0));
  REQUIRE(right.cte == Approx(0.5));
  REQUIRE(right.steering > 0.0);  // turns left, back onto the line

  const auto left = run(path, state(2.0, 0.5, 0.0));
  REQUIRE(left.cte == Approx(-0.5));
  REQUIRE(left.steering < 0.0);
}

TEST_CASE("steering and speed stay within the limits", "[stanley]")
{
  const auto p = params();

  // far off and pointing away from the path: both terms push the same way, past the limit
  const auto away_right = run(straight_path(), state(2.0, -5.0, -M_PI / 2));
  REQUIRE(away_right.steering == Approx(p.max_steering_angle));
  const auto away_left = run(straight_path(), state(2.0, 5.0, M_PI / 2));
  REQUIRE(away_left.steering == Approx(-p.max_steering_angle));

  // path speed above the cap
  const auto fast = straight_path(0.0, 0.2, 50, 8.0);
  REQUIRE(run(fast, state(1.0, 0.0, 0.0)).speed == Approx(p.speed_limit));

  // cap off: the path speed is used as is
  auto uncapped = p;
  uncapped.speed_limit_active = false;
  REQUIRE(run(fast, state(1.0, 0.0, 0.0), uncapped).speed == Approx(8.0));

  // negative path speed is clamped to 0 when the cap is on
  const auto backwards = straight_path(0.0, 0.2, 50, -1.0);
  REQUIRE(run(backwards, state(1.0, 0.0, 0.0)).speed == Approx(0.0));
}

TEST_CASE("duplicate path points are dropped", "[stanley]")
{
  // a doubled point in the middle, and a closing point that repeats the first
  std::vector<geometry_msgs::msg::PoseStamped> poses = {
    pose_at(0, 0, 1), pose_at(0, 0, 1), pose_at(1, 0, 1), pose_at(2, 0, 1),
    pose_at(2, 0, 1), pose_at(3, 0, 1), pose_at(0, 0, 1)};
  stanley::drop_duplicate_points(poses);
  REQUIRE(poses.size() == 4);
  REQUIRE(poses.front().pose.position.x == Approx(0.0));
  REQUIRE(poses.back().pose.position.x == Approx(3.0));

  // a closed loop: no full-lock steering at the seam (the once-per-lap bug)
  auto loop = closed_circle();
  stanley::drop_duplicate_points(loop.poses);
  REQUIRE(loop.poses.size() == 100);
  const auto n = loop.poses.size();
  for (size_t i : {n - 3, n - 2, n - 1, size_t{0}, size_t{1}, size_t{2}}) {
    const auto & w = loop.poses[i].pose.position;
    const double tangent = std::atan2(w.x, -w.y);  // counter-clockwise
    const auto r = run(loop, state(w.x, w.y, tangent));
    INFO("waypoint " << i);
    REQUIRE(std::abs(r.steering) < 0.1);
  }
}

TEST_CASE("cross-track error is the distance to the line, not to a waypoint", "[stanley]")
{
  // car 0.3 m right of a straight path with 0.5 m spacing (like the car's raceline),
  // angled 0.3 rad toward it, moved along across several waypoints: measuring to the
  // nearest waypoint would saw-tooth here, the distance to the line must not
  const auto path = straight_path(0.0, 0.5, 30);
  const auto p = params();
  const double yaw = 0.3;
  for (double fx = 3.0; fx <= 6.0; fx += 0.05) {
    // place the base so the front axle is at (fx, -0.3)
    const auto s = state(fx - p.wheelbase * std::cos(yaw), -0.3 - p.wheelbase * std::sin(yaw), yaw);
    const auto r = run(path, s, p);
    INFO("front axle x = " << fx);
    REQUIRE(r.cte == Approx(0.3).margin(1e-9));
    REQUIRE(r.heading_error == Approx(-yaw).margin(1e-9));
  }
}

TEST_CASE("speed look-ahead brakes before a slow section", "[stanley]")
{
  // straight path, 0.5 m spacing: 4 m/s until x = 5 m, then 2 m/s
  nav_msgs::msg::Path path;
  for (int i = 0; i < 30; ++i) {
    path.poses.push_back(pose_at(0.5 * i, 0.0, 0.5 * i < 5.0 ? 4.0 : 2.0));
  }
  auto p = params();
  const auto s = state(1.0, 0.0, 0.0, 4.0);  // front axle at x = 1.324, 3.7 m before the slow part

  // off: the speed of the closest waypoint
  REQUIRE(run(path, s, p).speed == Approx(4.0));

  // 0.5 s at 4 m/s = 2 m ahead: still all fast
  p.speed_lookahead_s = 0.5;
  REQUIRE(run(path, s, p).speed == Approx(4.0));

  // 1 s at 4 m/s = 4 m ahead: reaches the slow part, so brake now
  p.speed_lookahead_s = 1.0;
  REQUIRE(run(path, s, p).speed == Approx(2.0));

  // standing still looks nowhere ahead
  REQUIRE(run(path, state(1.0, 0.0, 0.0, 0.0), p).speed == Approx(4.0));
}

TEST_CASE("open path (local planner): no wrap from the last point to the first", "[stanley]")
{
  // a straight open path along x, 2 m/s, except its first point is slow (1 m/s)
  auto path = straight_path(0.0, 0.2, 20, 2.0);
  path.poses.front().pose.position.z = 1.0;
  // car near the end, on the line, facing along it: the front axle is past the last point
  const auto s = state(3.7, 0.0, 0.0);

  auto open = params();
  open.closed = false;
  const auto r = run(path, s, open);
  // it keeps the last segment's heading (along x), not last -> first (back towards the origin)
  REQUIRE(r.heading_error == Approx(0.0).margin(1e-9));
  REQUIRE(r.cte == Approx(0.0).margin(1e-9));
  REQUIRE(r.steering == Approx(0.0).margin(1e-9));

  // the closed-loop reading of the same path wraps and wants to turn around
  const auto wrapped = run(path, s, params());
  REQUIRE(std::abs(wrapped.heading_error) > 3.0);

  // the speed look-ahead stops at the end instead of wrapping to the slow first point
  open.speed_lookahead_s = 5.0;
  REQUIRE(run(path, s, open).speed == Approx(2.0));
}

TEST_CASE("open path: behind the first point stays on the first segment", "[stanley]")
{
  auto open = params();
  open.closed = false;
  // path starts at x = 1 m; car's front axle is just behind it, offset 0.1 m to the right
  nav_msgs::msg::Path path;
  for (int i = 0; i < 10; ++i) {
    path.poses.push_back(pose_at(1.0 + 0.2 * i, 0.0, 2.0));
  }
  const auto r = run(path, state(0.5, -0.1, 0.0), open);
  REQUIRE(r.heading_error == Approx(0.0).margin(1e-9));
  REQUIRE(r.cte == Approx(0.1).margin(1e-9));  // right of the path
  REQUIRE(r.steering > 0.0);                     // steers left, back towards it
}

TEST_CASE("feedforward and yaw damping are off by default", "[stanley]")
{
  auto s = state(1.0, 0.0, 0.0);
  s.yaw_rate = 1.0;
  const auto r = run(straight_path(), s);
  REQUIRE(r.ff_term == 0.0);
  REQUIRE(r.yaw_term == 0.0);
  REQUIRE(r.steering == Approx(0.0).margin(1e-9));
}

TEST_CASE("path curvature: a 5 m circle bends left at 0.2 per m, a straight not at all", "[stanley]")
{
  const auto circle = closed_circle(5.0, 200);
  REQUIRE(stanley::path_curvature(circle, 37, 0.6, true) == Approx(0.2).epsilon(0.03));
  auto cw = circle;
  std::reverse(cw.poses.begin(), cw.poses.end());
  REQUIRE(stanley::path_curvature(cw, 37, 0.6, true) == Approx(-0.2).epsilon(0.03));
  REQUIRE(stanley::path_curvature(straight_path(), 10, 0.6, false) == Approx(0.0).margin(1e-9));
  REQUIRE(stanley::path_curvature(straight_path(), 0, 0.6, false) == Approx(0.0).margin(1e-9));  // open path's end
}

TEST_CASE("feedforward: the steering a bend needs, more with understeer and speed", "[stanley]")
{
  auto circle = closed_circle(5.0, 200);
  stanley::drop_duplicate_points(circle.poses);   // as the node does: the start point is repeated at the end
  auto p = params();
  p.k_ff = 1.0;
  const auto s = state(5.0, 0.0, M_PI / 2, 3.0);   // on the circle, facing along it
  const auto plain = run(circle, s, p);
  REQUIRE(plain.ff_term == Approx(p.wheelbase / 5.0).epsilon(0.05));
  p.understeer = 0.05;
  const auto us = run(circle, s, p);
  REQUIRE(us.ff_term == Approx((p.wheelbase + 0.05 * 9.0) / 5.0).epsilon(0.05));
  REQUIRE(us.steering > plain.steering);
}

TEST_CASE("yaw damping opposes yaw beyond what the path asks for", "[stanley]")
{
  auto p = params();
  p.k_yaw = 0.1;
  auto s = state(1.0, 0.0, 0.0, 5.0);
  s.yaw_rate = 1.0;                            // turning left on a straight
  const auto r = run(straight_path(0.0, 0.2, 50, 5.0), s, p);
  REQUIRE(r.yaw_term == Approx(-0.1));
  REQUIRE(r.steering == Approx(-0.1));          // steers right against it
  s.yaw_rate = std::numeric_limits<double>::quiet_NaN();   // no measurement: no damping
  REQUIRE(run(straight_path(0.0, 0.2, 50, 5.0), s, p).yaw_term == 0.0);
}

TEST_CASE("speed schedule: full gains when slow, 1/v above gain_speed, never below gain_min", "[stanley]")
{
  auto p = params();
  p.speed_limit = 20.0;
  p.gain_speed = 4.0;
  p.gain_min = 0.35;
  const auto path = straight_path(0.0, 0.2, 50, 10.0);
  const auto plain = run(path, state(1.0, 0.0, 0.1, 3.0));   // pointing 0.1 rad off the line
  const auto slow = run(path, state(1.0, 0.0, 0.1, 3.0), p);
  REQUIRE(slow.gain_factor == Approx(1.0));
  REQUIRE(slow.heading_term == Approx(plain.heading_term));
  const auto fast = run(path, state(1.0, 0.0, 0.1, 8.0), p);
  REQUIRE(fast.gain_factor == Approx(0.5));
  REQUIRE(fast.heading_term == Approx(0.5 * plain.heading_term));
  REQUIRE(run(path, state(1.0, 0.0, 0.1, 20.0), p).gain_factor == Approx(0.35));
}

TEST_CASE("grip cap: full lock when slow, limited at speed, off at 0", "[stanley]")
{
  auto p = params();
  p.speed_limit = 20.0;
  p.max_steering_angle = 0.35;
  p.understeer = 0.05;
  p.max_lat_accel = 4.5;
  const auto path = straight_path(0.0, 0.2, 50, 10.0);
  // 1 m left of the line, pointing 0.6 rad further away, at 7.4 m/s: plain Stanley wants full lock
  const auto off = run(path, state(1.0, 1.0, 0.6, 7.4), [&] { auto q = p; q.max_lat_accel = 0.0; return q; }());
  REQUIRE(std::abs(off.steering) == Approx(0.35));
  const auto capped = run(path, state(1.0, 1.0, 0.6, 7.4), p);
  const double cap = 4.5 * (p.wheelbase / (7.4 * 7.4) + 0.05);
  REQUIRE(capped.steer_cap == Approx(cap));
  REQUIRE(std::abs(capped.steering) == Approx(cap));
  REQUIRE(capped.steering * off.steering > 0.0);       // same direction
  // slow: the cap is above full lock, so it changes nothing
  const auto slow = run(path, state(1.0, 1.0, 0.6, 2.0), p);
  REQUIRE(slow.steer_cap == Approx(0.35));
}
