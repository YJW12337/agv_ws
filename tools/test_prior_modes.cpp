// Standalone regression checks. See readme.txt for the compile command.
#include "../src/FAST_LIO_ROS2/src/prior_alignment.hpp"
#include "../src/fastlio_nav2_localization/src/prior_attempt.hpp"
#include <cstdio>
#include <limits>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "Failed at %d: %s\n", \
  __LINE__, #expr); return 1; } } while (false)

int main()
{
  using Vec = Eigen::Vector3d;
  using Quat = Eigen::Quaterniond;
  using Angle = Eigen::AngleAxisd;
  fast_lio::PriorAlignment a;
  const Vec t(12.4, -7.3, 0.55), pos(2, 1, 0.4), body(3.5, 0.4, 1.1);
  const Quat anchor(Angle(0.73, Vec::UnitZ()));
  const Quat rot(Angle(-0.21, Vec(1, 3, 4).normalized()));
  const Vec n = Vec(2, -4, 1).normalized(), target(9.5, 0.7, -1);
  const double dz = 1.24;
  CHECK(a.assign(anchor, t, dz));
  // Equivalence to moving each prior point back into odom, including Z offset.
  const Vec p = rot * body + pos;
  const Vec target_odom = anchor.inverse() * (target - t) + dz * Vec::UnitZ();
  const Vec normal = a.odomNormal(n);
  CHECK(std::abs((p - target_odom).norm() - (a.mapPoint(p) - target).norm()) < 1e-10);
  CHECK(std::abs(normal.dot(p - target_odom) - n.dot(a.mapPoint(p) - target)) < 1e-10);

  const double h = 1e-6;
  const Vec attitude = body.cross(rot.inverse() * normal);
  for (int i = 0; i < 3; ++i) {
    const Vec axis = Vec::Unit(i);
    const Vec dp = a.mapPoint(p + h * axis) - a.mapPoint(p - h * axis);
    const Vec dr = a.mapPoint(rot * Angle(h, axis) * body + pos) -
                   a.mapPoint(rot * Angle(-h, axis) * body + pos);
    CHECK(std::abs(n.dot(dp) / (2 * h) - normal[i]) < 1e-8);
    CHECK(std::abs(n.dot(dr) / (2 * h) - attitude[i]) < 1e-8);
  }

  // A yaw correction pivoting about the current vehicle position.
  const Vec origin(30, 5, 0);
  const Quat yaw(Angle(std::atan2(0.20, 84.0), Vec::UnitZ()));
  CHECK(a.assign(yaw, origin - yaw * origin, 0));
  CHECK((a.mapPoint(origin) - origin).norm() < 1e-10);
  CHECK(std::abs((a.mapPoint(origin + Vec(84, 0, 0)) - origin).y() - 0.20) < 1e-5);
  const Vec before = a.mapPoint(p);
  CHECK(!a.assign(Quat(0, 0, 0, 0), t, 0));
  CHECK(!a.assign(anchor, t, std::numeric_limits<double>::quiet_NaN()));
  CHECK(a.mapPoint(p) == before);

  prior_localization::Attempt attempt;
  CHECK(!attempt.read({21, -19, 44}));
  CHECK(!attempt.read({21, -1000000002, 110, 100, 0, -19, 44}));
  CHECK(attempt.read({21, -1000000002, 100, 150, 0, -19, -1000000001, 44}));
  CHECK(!attempt.expired(149, 99));
  CHECK(attempt.expired(150, 0));
  CHECK(attempt.expired(120, 100));
  CHECK(attempt.allowed(false, true));
  CHECK(attempt.allowed(true, false));
  CHECK(!attempt.allowed(true, true));
  CHECK(attempt.read({21, -1000000002, 200, 250, 300, -9, 44}));
  CHECK(!attempt.expired(220, 180));
  CHECK(attempt.allowed(true, true));
  std::puts("Prior alignment and attempt policy checks passed");
}
