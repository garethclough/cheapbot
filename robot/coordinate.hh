#ifndef COORDINATE_HH
#define COORDINATE_HH

// A point in the world, in metres.
struct Coordinate {
    double x;
    double y;

    // Reset to the origin (0, 0).
    void clear() {
        x = 0.0;
        y = 0.0;
    }
};

#endif
