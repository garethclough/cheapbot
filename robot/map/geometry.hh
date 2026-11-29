#ifndef GEOMETRY_HH
#define GEOMETRY_HH

#include <vector>
#include "coordinate.hh"
#include "corner.hh"
#include "wall.hh"
#include "room_metrics.hh"

// The maths the map is built with: distances, crossings, inside tests and
// fitting lines to points. Nothing here knows about rooms or robots.
// Call as Geometry::distanceToSegment(...) and so on.
class Geometry
{
public:
    // Distance from p to the nearest point of the segment a-b.
    static double distanceToSegment(const Coordinate& p, const Coordinate& a, const Coordinate& b);

    // True if the segments p1-p2 and q1-q2 cross each other.
    static bool segmentsCross(const Coordinate& p1, const Coordinate& p2,
                              const Coordinate& q1, const Coordinate& q2);

    // True if p is strictly inside the triangle a-b-c.
    static bool insideTriangle(const Coordinate& p, const Coordinate& a,
                               const Coordinate& b, const Coordinate& c);

    // True if p is inside a convex polygon (corners in order, either way round).
    static bool insideConvexPolygon(const std::vector<Corner>& polygon, const Coordinate& p);

    // Distance from p to the infinite line ax + by + c = 0 (a, b of unit length).
    static double distanceToLine(const Coordinate& p, const Wall& line);

    // The line that best fits the points (total least squares). Only the
    // line (a, b, c) is filled in, not its ends.
    static Wall fitLine(const std::vector<Coordinate>& points);

    // Where two lines cross. False if they're parallel.
    static bool intersectLines(const Wall& w1, const Wall& w2, Corner& corner);

    // True if p lies along the wall's segment, or beyond either end by no
    // more than `tolerance` metres.
    static bool nearSegment(const Corner& p, const Wall& wall, double tolerance);

    // Put the corners in order round their centre (anticlockwise).
    static void sortAroundCentre(std::vector<Corner>& corners);

    // Area and perimeter of a polygon.
    static RoomMetrics polygonSize(const std::vector<Corner>& corners);
};

#endif
