
#ifndef ROOM_HH
#define ROOM_HH

#include <vector>
#include <limits>
#include <algorithm>
#include "wall.hh"
#include "corner.hh"
#include "room_metrics.hh"
#include "geometry.hh"

class Room
{
public:
    int id = 0;       // position in the map's list of rooms; can change
    int number = 0;   // for people: 1, 2, 3..., kept from one update to the next

    std::vector<Wall> walls;
    std::vector<Corner> corners;

    RoomMetrics metrics;

    bool closed = false;

    // True if p is inside the room's outline (rooms are convex: p must be
    // on the same side of every side).
    bool contains(const Coordinate &p) const {
        if (corners.size() < 3)
            return false;
        double sign = 0.0;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const Corner &a = corners[i];
            const Corner &b = corners[(i + 1) % corners.size()];
            double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            if (cross == 0.0)
                continue;
            if (sign == 0.0)
                sign = cross;
            else if (cross * sign < 0.0)
                return false;
        }
        return true;
    }

    // Distance from p to the nearest side of the outline, metres.
    double distanceToOutline(const Coordinate &p) const {
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const Corner &a = corners[i];
            const Corner &b = corners[(i + 1) % corners.size()];
            best = std::min(best, Geometry::distanceToSegment(p, {a.x, a.y}, {b.x, b.y}));
        }
        return best;
    }

    // The middle of the room (average of its corners).
    Coordinate centre() const {
        Coordinate c{0.0, 0.0};
        for (const Corner &corner : corners) {
            c.x += corner.x;
            c.y += corner.y;
        }
        if (!corners.empty()) {
            c.x /= corners.size();
            c.y /= corners.size();
        }
        return c;
    }
};

#endif