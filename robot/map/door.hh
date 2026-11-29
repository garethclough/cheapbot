#ifndef DOOR_HH
#define DOOR_HH

#include "coordinate.hh"

// An open door, seen by the lidar: its leaf, from the hinge (at one side of
// a doorway) to its free edge, standing out into the room it opens into.
class Door
{
public:
    Coordinate hinge{0.0, 0.0};
    Coordinate end{0.0, 0.0};     // the leaf's free edge
    int doorway = -1;             // index in the map's doorways
    int room = -1;                // id of the room it opens into (-1 = not known)
    double width = 0.0;           // leaf width seen, metres
};

#endif
