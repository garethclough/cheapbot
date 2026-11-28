
#ifndef DOORWAY_HH
#define DOORWAY_HH

#include "corner.hh"

class Doorway
{
public:
    int roomA = -1;
    int roomB = -1;

    Corner start;
    Corner end;

    double width = 0.0;
};

#endif
