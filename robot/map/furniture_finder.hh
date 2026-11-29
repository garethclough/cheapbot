#ifndef FURNITURE_FINDER_HH
#define FURNITURE_FINDER_HH

#include <vector>
#include "door.hh"
#include "doorway.hh"
#include "furniture.hh"
#include "room.hh"
#include "scan.hh"

// Finding furniture: groups of points inside a room that aren't its walls.
class FurnitureFinder
{
public:
    // A box round each group of points well inside a room (not on its
    // outline, not by a doorway, not on an open door), lined up with the
    // house's walls, which run at wallDirection (radians, modulo 90 degrees).
    static std::vector<Furniture> find(const std::vector<Room>& rooms,
                                       const std::vector<Scan>& scans,
                                       const std::vector<Doorway>& doorways,
                                       const std::vector<Door>& doors,
                                       double wallDirection);
};

#endif
