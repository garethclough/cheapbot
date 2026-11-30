#ifndef TRIP_MODE_HH
#define TRIP_MODE_HH

#include <chrono>
#include <string>
#include <vector>

#include "coordinate.hh"
#include "mode.hh"
#include "route_planner.hh"

// Drive a Trip (from RoutePlanner): to each waypoint in turn, turning on the
// spot to face it if it's more than 10 degrees off, otherwise driving
// towards it and steering as it goes. Before crossing a doorway it stops for
// a scan to fix its position. If something is in the way, it backs up a
// little and tells tripBlocked(), which plans again (replace()); at the last
// waypoint it tells tripArrived().
class TripMode : public Mode
{
public:
    using Mode::Mode;

    // A new trip.
    void start(const Trip &trip);
    // A new route for the same trip, after it was blocked: the count of
    // new routes carries on.
    void replace(const Trip &trip);
    void step() override;
    std::string describe() const override;

    const Trip &trip() const { return trip_; }
    // New routes this trip has needed so far.
    int replans() const { return replans_; }

private:
    // Steps of the stop-and-scan before a doorway (see Trip::scanBefore).
    enum class DoorwayScanStep { NONE, SETTLE, WAIT_FOR_SCAN };
    // Backing up after finding the way blocked (see startRecovery).
    enum class Recovery { NONE, BACKING_UP };

    void doorwayScan();
    void startRecovery(const std::string &why, const std::vector<Coordinate> &blocking);

    Trip trip_;
    int replans_ = 0;
    DoorwayScanStep doorwayScanStep = DoorwayScanStep::NONE;
    std::chrono::steady_clock::time_point doorwayStoppedAt;
    Recovery recovery = Recovery::NONE;
    std::chrono::steady_clock::time_point recoveryUntil;
};

#endif
