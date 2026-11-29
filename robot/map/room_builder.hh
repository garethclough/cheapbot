#ifndef ROOM_BUILDER_HH
#define ROOM_BUILDER_HH

#include <vector>
#include "coordinate.hh"
#include "doorway.hh"
#include "room.hh"
#include "scan.hh"
#include "wall.hh"
#include "wall_group.hh"

// Building room outlines from the house's walls.
class RoomBuilder
{
public:
    // One room around where the robot first scanned and one either side of
    // each doorway, each the area enclosed by the wall lines around it, with
    // the fronts of furniture against walls left out. Also fills in which
    // rooms each doorway joins, and drops "doorways" that are really gaps in
    // a piece of furniture.
    //   scans, scanOrigins: every scan, and where the robot was for each
    //   referenceWeights:   trust in each scan point (less: seen through a doorway)
    //   walls:              every wall piece found
    static std::vector<Room> buildRooms(const std::vector<WallGroup>& structuralWalls,
                                        const std::vector<Scan>& scans,
                                        const std::vector<Coordinate>& scanOrigins,
                                        const std::vector<double>& referenceWeights,
                                        const std::vector<Wall>& walls,
                                        std::vector<Doorway>& doorways);
};

#endif
