#ifndef EXPLORER_HH
#define EXPLORER_HH

#include <deque>
#include <optional>
#include <string>

#include "align_mode.hh"
#include "coordinate.hh"
#include "mode.hh"
#include "move_and_scan_mode.hh"
#include "scan_room_mode.hh"
#include "trip_mode.hh"

class Robot;
class RoutePlanner;

// Runs the modes: which one is current, and what comes next when one
// finishes. Mostly that's Explore House (line up, a first look, the middle
// of the first room, then each room in turn, scanned from more than one
// spot); the GUI's single commands (start_scan, next_room, move_and_scan)
// start a mode directly.
// The command methods fill in `message` for the GUI's reply and return true
// if the command was accepted. Call everything with robot.cc's dataMutex held.
class Explorer : private ModeEvents
{
public:
    Explorer(Robot &robot, RoutePlanner &planner);

    // Called 20 times a second: step the current mode, unless stopped.
    void step();
    // One line on what the robot is doing, for the GUI's status bar.
    std::string describe() const;
    bool exploring() const { return exploringHouse; }
    bool stopped() const { return stopped_; }

    // Back to idle, with every set of coordinates reset to where the robot is.
    void reset();
    bool exploreHouse(std::string &message);
    bool startScan(std::string &message);
    bool nextRoom(std::string &message);
    bool moveAndScan(double targetYaw, std::string &message);
    bool stop(std::string &message);
    bool carryOn(std::string &message);

private:
    // ModeEvents
    void roomScanDone() override;
    void alignDone() override;
    void tripArrived() override;
    void tripBlocked() override;
    void modeEnded() override;

    // Explore house: set off for the next room, or stop if there isn't one.
    void continueExploring();
    void startAlign();
    // Lined up: reset every set of coordinates to here and scan the room.
    void startFromHere();
    void startTrip(const Trip &trip);
    // The trip to the next spot in viewpointQueue that the robot can get
    // to. False when there are none left.
    bool nextViewpointTrip(Trip &next, std::string &message);
    void giveUpTrip(const std::string &why);
    bool busy() const;

    static constexpr int MAX_EXPLORE_ROOMS = 20;
    static constexpr int MAX_REPLANS = 3;   // per trip, then it gives up

    Robot &robot;
    RoutePlanner &planner;

    ScanRoomMode scanRoom;
    AlignMode align;
    TripMode trip;
    MoveAndScanMode moveAndScanMode;
    MoveForwardMode moveForward;
    // The mode being run; nullptr when idle (STOP).
    Mode *mode = nullptr;

    // Explore house: after each room scan, go on to the next unvisited room
    // by itself, until there are none left. Rooms visited so far on this
    // run, as a safety limit in case the planner keeps offering the same room.
    bool exploringHouse = false;
    int roomsExplored = 0;
    // Stopped by the GUI's Stop button part way through exploring:
    // everything stays as it is (step() does nothing) until Continue.
    bool stopped_ = false;
    // How the last exploration ended, for the status bar (shown until
    // something else starts).
    std::string finishedStatus;
    // How an exploration starts. The map's walls have to run along its
    // axes, so first turn square on to the walls, from one scan, and reset
    // all the coordinates there (LINE_UP). Then a first look round the room
    // (LOOK), only to find its middle; drive as near the middle as is clear
    // (GO_TO_MIDDLE), line up again, reset the coordinates again, and start
    // the real map (DONE).
    enum class ExploreStart { LINE_UP, LOOK, GO_TO_MIDDLE, DONE };
    ExploreStart exploreStart = ExploreStart::DONE;
    // Other places to scan the current room from, after the scan where the
    // robot arrives: they see the other sides of the furniture and the walls
    // it hid. One across the room, or, if something stands in the middle of
    // the room, spots all the way round it. Worked out once per room
    // (viewpointsPlanned), then visited in turn.
    std::deque<Coordinate> viewpointQueue;
    bool viewpointsPlanned = false;
    int viewpointRoomNumber = -1;
    // The middle of the first room, as the first look found it (moved into
    // the new coordinates at the reset). From beside something in the
    // middle, the first proper scan may not show the whole room (it hides
    // part of the far wall), so the spots round it are worked out from this
    // instead.
    std::optional<Coordinate> firstRoomMiddle;
};

#endif
