#ifndef DOORWAY_FINDER_HH
#define DOORWAY_FINDER_HH

#include <vector>
#include "coordinate.hh"
#include "doorway.hh"
#include "scan.hh"
#include "wall.hh"
#include "wall_group.hh"

// Finding doorways: gaps in the house's walls that the robot could see
// clearly from where it scanned.
class DoorwayFinder
{
public:
    // Gaps 0.8 to 2.6 m wide in the structural walls, with nothing in the
    // way between them and some place the robot scanned from. `walls` (all
    // the wall pieces found) is for open doors: a door opened right back
    // lies across the wall beside its doorway and hides it, so the gap looks
    // wider, with the door in the way; the doorway is then only the part of
    // the gap on the other side of the door's hinge.
    static std::vector<Doorway> find(const std::vector<WallGroup>& structuralWalls,
                                     const std::vector<Scan>& scans,
                                     const std::vector<Coordinate>& scanOrigins,
                                     const std::vector<Wall>& walls = {},
                                     const std::vector<Coordinate>& lidarOrigins = {});

    // The same doorway is often found twice (once from each face of its
    // wall): keep one of each, the narrowest.
    static std::vector<Doorway> mergeDuplicates(const std::vector<Doorway>& doorways);
};

#endif
