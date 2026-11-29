#ifndef DOOR_FINDER_HH
#define DOOR_FINDER_HH

#include <vector>
#include "door.hh"
#include "doorway.hh"
#include "room.hh"
#include "wall.hh"

// Finding open doors: a door leaf is a straight piece the size of a door,
// hinged at one side of a doorway and standing out into a room at an angle
// to the wall. (A shut door looks like more wall, so its doorway isn't found
// in the first place.)
class DoorFinder
{
public:
    // At most one door per doorway, from the wall pieces found in the scans.
    static std::vector<Door> find(const std::vector<Doorway>& doorways,
                                  const std::vector<Wall>& walls,
                                  const std::vector<Room>& rooms);

    // True if p is on (within `margin` of) one of the doors' leaves.
    static bool onDoor(const std::vector<Door>& doors, const Coordinate& p, double margin);
};

#endif
