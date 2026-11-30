#ifndef SCAN_ROOM_MODE_HH
#define SCAN_ROOM_MODE_HH

#include "mode.hh"

// Scan the room from where the robot stands: four lidar views a quarter
// turn apart, each added to the map, then turn back to the starting
// heading. Tells roomScanDone() when finished.
class ScanRoomMode : public Mode
{
public:
    using Mode::Mode;

    // roomName is for the status bar ("room 2"). clearMapFirst starts a new
    // map with the first view; otherwise the rooms already mapped are kept.
    void start(const std::string &roomName, bool clearMapFirst);
    void step() override;
    std::string describe() const override;

private:
    enum class Step { INIT, WAIT_FOR_ROOM_SCAN, TURN, WAIT_FOR_TURN };

    // this must be at least 4 otherwise the ScanMap.match function doesnt find the walls from the previous scan
    static constexpr int numScans = 4;

    void reset();
    float getTurnAngle() const;

    Step step_ = Step::INIT;
    int currentScan = 0;
    // The first scan normally clears the map. A scan of a newly entered room
    // turns this off, so the rooms already mapped are kept.
    bool clearMapFirst = true;
    // Heading when the scan started. Turns are relative to it, so all four
    // directions are covered whichever way the robot is facing (e.g. after
    // driving into a room through a doorway).
    double startYaw = 0.0;
    // Heading to stop at during WAIT_FOR_TURN.
    double turnTargetYaw = 0.0;
    std::string roomName = "this room";
};

#endif
