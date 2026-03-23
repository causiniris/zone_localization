#pragma once
#include <vector>
#include <cmath>

namespace zone_localization
{
struct Point2D
{
  double x{0.0};
  double y{0.0};
};

inline bool pointInPolygon(const Point2D &p, const std::vector<Point2D> &poly)
{
  if (poly.size() < 3) return false;
  bool inside = false;
  size_t j = poly.size() - 1;
  for (size_t i = 0; i < poly.size(); ++i) {
    const auto &pi = poly[i];
    const auto &pj = poly[j];
    const bool intersect = ((pi.y > p.y) != (pj.y > p.y)) &&
      (p.x < (pj.x - pi.x) * (p.y - pi.y) / ((pj.y - pi.y) + 1e-12) + pi.x);
    if (intersect) inside = !inside;
    j = i;
  }
  return inside;
}

inline double distancePointToSegment(const Point2D &p, const Point2D &a, const Point2D &b)
{
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double wx = p.x - a.x;
  const double wy = p.y - a.y;
  const double c1 = vx * wx + vy * wy;
  if (c1 <= 0.0) return std::hypot(p.x - a.x, p.y - a.y);
  const double c2 = vx * vx + vy * vy;
  if (c2 <= c1) return std::hypot(p.x - b.x, p.y - b.y);
  const double t = c1 / c2;
  const double px = a.x + t * vx;
  const double py = a.y + t * vy;
  return std::hypot(p.x - px, p.y - py);
}

inline double distanceToPolygonBoundary(const Point2D &p, const std::vector<Point2D> &poly)
{
  if (poly.size() < 2) return 1e9;
  double dmin = 1e9;
  for (size_t i = 0; i < poly.size(); ++i) {
    size_t j = (i + 1) % poly.size();
    dmin = std::min(dmin, distancePointToSegment(p, poly[i], poly[j]));
  }
  return dmin;
}
}  // namespace zone_localization