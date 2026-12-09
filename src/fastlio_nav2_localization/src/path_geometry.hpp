//=============================================================================
// path_geometry.hpp — 录制路径的纯几何处理 (不依赖 ROS, 可单独编译测试)
//
// 只做一件事: 把 5cm 一采的密集录制点抽稀成「每 ≤spacing 米一个点」,
// 但两种点必须保留:
//   1. 原地转向点: 位置几乎不动、朝向却转了几十度的那一段, 保留入弯点和出弯点.
//      丢了它回放时就不知道要在那里原地转, 会把拐角趟成一条斜直线.
//   2. 拐点: 窗口内偏离首尾弦超过 corner_tol 的极值点, 保证弯道不被弦切掉.
//      直线段偏离≈0, 所以直线段的点距就是 spacing (默认 5m).
//
// 只丢点不改点: 保留下来的点坐标/朝向与录制时完全一致, 不做任何平滑/拟合.
//=============================================================================

#ifndef FASTLIO_NAV2_LOCALIZATION__PATH_GEOMETRY_HPP_
#define FASTLIO_NAV2_LOCALIZATION__PATH_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace path_geom
{

struct Vec2d
{
  double x, y;
};

// 录制点: x/y/yaw + 时间戳
struct Pose
{
  double x, y, yaw, t;
};

inline double dist(const Vec2d & a, const Vec2d & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline double normalize_angle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// 点到线段 ab 的距离 (a==b 时退化成到点的距离)
inline double point_seg_dist(const Vec2d & p, const Vec2d & a, const Vec2d & b)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-12) return dist(p, a);
  double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

// 抽稀: 每 <=spacing 一个点, 原地转向段整段保留(入弯+出弯), 拐点不被切掉.
//   inplace_dist   : 判定原地转向时, 段内点到段首的最大距离 (m)
//   inplace_yaw_deg: 段内累计转角超过这个值才算原地转向 (deg)
inline std::vector<Pose> decimate_path(
  const std::vector<Pose> & in,
  double spacing,
  double corner_tol,
  double inplace_dist,
  double inplace_yaw_deg)
{
  const size_t n = in.size();
  if (n < 3 || spacing <= 0.0) return in;

  // ---- 1) 找原地转向段, 标记必须保留的入弯/出弯点 ----
  std::vector<char> force(n, 0);
  force[0] = 1;
  force[n - 1] = 1;
  {
    const double yaw_need = inplace_yaw_deg * M_PI / 180.0;
    size_t s = 1;
    while (s + 1 < n) {
      double cum_yaw = 0.0;
      size_t e = s;
      while (e + 1 < n) {
        const double d = std::hypot(in[e + 1].x - in[s].x, in[e + 1].y - in[s].y);
        if (d > inplace_dist) break;
        cum_yaw += std::fabs(normalize_angle(in[e + 1].yaw - in[e].yaw));
        ++e;
        if (cum_yaw >= yaw_need) break;
      }
      if (e > s && cum_yaw >= yaw_need) {
        force[s] = 1;   // 入弯点: 记录转之前的位置/朝向
        force[e] = 1;   // 出弯点: 位置几乎相同, 朝向已转完
        s = e + 1;
      } else {
        ++s;
      }
    }
  }

  // ---- 2) 贪心抽稀 ----
  std::vector<Pose> out;
  out.push_back(in.front());
  size_t last = 0;
  while (last + 1 < n) {
    // 从 last 往后, 距离不超过 spacing 的最远点
    size_t reach = last + 1;
    while (reach + 1 < n &&
      std::hypot(in[reach + 1].x - in[last].x, in[reach + 1].y - in[last].y) <= spacing)
    {
      ++reach;
    }

    // 窗口内第一个必须保留的点优先 —— 原地转向的入弯点不能被跨过去
    size_t target = reach;
    for (size_t k = last + 1; k <= reach; ++k) {
      if (force[k]) {
        target = k;
        break;
      }
    }

    // 拐点保护: 窗口内偏离首尾弦最远的点超过 corner_tol 就先采它
    if (target > last + 1) {
      double max_dev = 0.0;
      size_t max_i = last + 1;
      for (size_t m = last + 1; m < target; ++m) {
        const double dev = point_seg_dist(
          {in[m].x, in[m].y}, {in[last].x, in[last].y}, {in[target].x, in[target].y});
        if (dev > max_dev) {
          max_dev = dev;
          max_i = m;
        }
      }
      if (max_dev > corner_tol) target = max_i;
    }

    if (target <= last) target = last + 1;   // 保险: 必须往前走
    out.push_back(in[target]);
    last = target;
  }
  return out;
}

}  // namespace path_geom

#endif  // FASTLIO_NAV2_LOCALIZATION__PATH_GEOMETRY_HPP_
