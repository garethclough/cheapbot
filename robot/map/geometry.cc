#include "geometry.hh"

#include <algorithm>
#include <cmath>

// See geometry.hh for what each function does.

double Geometry::distanceToSegment(const Coordinate& p, const Coordinate& a, const Coordinate& b)
{
    const double vx = b.x - a.x, vy = b.y - a.y;
    const double lengthSquared = vx * vx + vy * vy;
    double t = 0.0;
    if (lengthSquared > 1e-12)
        t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / lengthSquared, 0.0, 1.0);
    return std::hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

// True if segments p1-p2 and q1-q2 cross.
bool Geometry::segmentsCross(const Coordinate& p1, const Coordinate& p2,
                   const Coordinate& q1, const Coordinate& q2)
{
    auto side = [](const Coordinate& a, const Coordinate& b, const Coordinate& c) {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    };
    double d1 = side(q1, q2, p1), d2 = side(q1, q2, p2);
    double d3 = side(p1, p2, q1), d4 = side(p1, p2, q2);
    return d1 * d2 < 0.0 && d3 * d4 < 0.0;
}

// True if p is strictly inside triangle a-b-c.
bool Geometry::insideTriangle(const Coordinate& p, const Coordinate& a,
                    const Coordinate& b, const Coordinate& c)
{
    auto side = [](const Coordinate& o, const Coordinate& e, const Coordinate& q) {
        return (e.x - o.x) * (q.y - o.y) - (e.y - o.y) * (q.x - o.x);
    };
    const double d1 = side(a, b, p);
    const double d2 = side(b, c, p);
    const double d3 = side(c, a, p);
    return (d1 > 0 && d2 > 0 && d3 > 0) || (d1 < 0 && d2 < 0 && d3 < 0);
}

bool Geometry::insideConvexPolygon(const std::vector<Corner>& polygon, const Coordinate& p)
{
    if (polygon.size() < 3)
        return false;

    double sign = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const Corner& a = polygon[i];
        const Corner& b = polygon[(i + 1) % polygon.size()];
        const double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        if (std::abs(cross) < 1e-9)
            continue;
        if (sign == 0.0)
            sign = cross;
        else if (cross * sign < 0.0)
            return false;
    }
    return true;
}

// Perpendicular distance from a point to a line
double Geometry::distanceToLine(
    const Coordinate& p,
    const Wall& line)
{
    return std::abs(
        line.a * p.x +
        line.b * p.y +
        line.c
    );
}

// Fit a line using Total Least Squares
// Returns normalised coefficients a, b, c
Wall Geometry::fitLine(const std::vector<Coordinate>& points)
{
    double mx = 0, my = 0;

    for (const auto& p : points) {
        mx += p.x;
        my += p.y;
    }

    mx /= points.size();
    my /= points.size();

    double xx = 0, yy = 0, xy = 0;

    for (const auto& p : points) {
        double dx = p.x - mx;
        double dy = p.y - my;

        xx += dx * dx;
        yy += dy * dy;
        xy += dx * dy;
    }

    // Direction of the principal axis
    double angle = 0.5 * std::atan2(
        2.0 * xy, xx - yy
    );

    // Normal to the fitted line
    double a = -std::sin(angle);
    double b =  std::cos(angle);

    double c = -(a * mx + b * my);

    return {a, b, c, {}, {}, 0, 0};
}

// Calculate intersection of two wall lines
bool Geometry::intersectLines(
    const Wall& w1,
    const Wall& w2,
    Corner& corner)
{
    double determinant =
        w1.a * w2.b - w2.a * w1.b;

    if (std::abs(determinant) < 1e-8)
        return false;

    corner.x = (
        w1.b * w2.c - w2.b * w1.c
    ) / determinant;

    corner.y = (
        w1.c * w2.a - w2.c * w1.a
    ) / determinant;

    return true;
}

// Check whether an intersection lies within or close to
// the finite extent of a wall segment.
bool Geometry::nearSegment(
    const Corner& p,
    const Wall& wall,
    double tolerance)
{
    double dx = wall.end.x - wall.start.x;
    double dy = wall.end.y - wall.start.y;

    double lengthSquared = dx * dx + dy * dy;

    if (lengthSquared < 1e-12)
        return false;

    double t = (
        (p.x - wall.start.x) * dx +
        (p.y - wall.start.y) * dy
    ) / lengthSquared;

    double extension = tolerance / std::sqrt(lengthSquared);

    return t >= -extension && t <= 1.0 + extension;
}

void Geometry::sortAroundCentre(std::vector<Corner>& corners)
{
    if (corners.size() < 3)
        return;

    double cx = 0;
    double cy = 0;

    for (const auto& p : corners) {
        cx += p.x;
        cy += p.y;
    }

    cx /= corners.size();
    cy /= corners.size();

    std::sort(
        corners.begin(),
        corners.end(),
        [cx, cy](const Corner& a, const Corner& b) {
            double angleA = std::atan2(
                a.y - cy, a.x - cx
            );

            double angleB = std::atan2(
                b.y - cy, b.x - cx
            );

            return angleA < angleB;
        }
    );
}

RoomMetrics Geometry::polygonSize(
    const std::vector<Corner>& corners)
{
    RoomMetrics result;

    if (corners.size() < 3)
        return result;

    double twiceArea = 0;

    for (size_t i = 0; i < corners.size(); ++i) {

        const auto& p1 = corners[i];
        const auto& p2 =
            corners[(i + 1) % corners.size()];

        twiceArea +=
            p1.x * p2.y - p2.x * p1.y;

        result.perimeter += std::hypot(
            p2.x - p1.x,
            p2.y - p1.y
        );
    }

    result.area = std::abs(twiceArea) / 2.0;

    return result;
}
