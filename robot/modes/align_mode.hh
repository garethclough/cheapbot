#ifndef ALIGN_MODE_HH
#define ALIGN_MODE_HH

#include <chrono>
#include <optional>

#include "mode.hh"

// Explore house: turn on the spot to the nearest heading square on to the
// walls, then wait a moment for the robot to come to rest. Tells
// alignDone() when it has.
class AlignMode : public Mode
{
public:
    using Mode::Mode;

    // findWalls: take a scan first to see which way the walls run (there's
    // no map to go by, or only one in old coordinates). Otherwise go by the
    // map's wall direction.
    void start(bool findWalls);
    void step() override;
    std::string describe() const override;

private:
    // Turn to the heading nearest the robot's that's square on to walls
    // running in direction `walls`; stay as it is if that isn't known.
    void aimAtWalls(const std::optional<double> &walls);

    // When the line-up turn finished (step waits a moment after it).
    std::optional<std::chrono::steady_clock::time_point> stoppedAt;
    // Waiting for the scan that shows which way the walls run (first line-up).
    bool waitingForWalls = false;
    double turnTargetYaw = 0.0;
};

#endif
