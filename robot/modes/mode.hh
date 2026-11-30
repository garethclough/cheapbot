#ifndef MODE_HH
#define MODE_HH

#include <string>

class Robot;

// What a mode tells whoever runs it (the Explorer) when it has finished, so
// that it can decide what comes next. A mode never starts another mode
// itself.
class ModeEvents
{
public:
    // ScanRoomMode: all four views taken and added to the map.
    virtual void roomScanDone() = 0;
    // AlignMode: turned square on to the walls and come to rest.
    virtual void alignDone() = 0;
    // TripMode: reached the last waypoint.
    virtual void tripArrived() = 0;
    // TripMode: found the way blocked and backed up; a new plan is needed.
    virtual void tripBlocked() = 0;
    // Nothing more to do: a move & scan finished, or a trip had no waypoints.
    virtual void modeEnded() = 0;

protected:
    ~ModeEvents() = default;
};

// One thing the robot does on its own over many loop() steps: scanning a
// room, lining up with the walls, driving a trip, ... Each mode keeps its
// own progress and is started by a start() of its own, with what it needs.
// Call everything with robot.cc's dataMutex held.
class Mode
{
public:
    Mode(Robot &robot, ModeEvents &events) : robot(robot), events(events) {}
    virtual ~Mode() = default;

    // Called 20 times a second while this is the current mode.
    virtual void step() = 0;
    // One line on what it's doing, for the GUI's status bar.
    virtual std::string describe() const = 0;

protected:
    Robot &robot;
    ModeEvents &events;
};

#endif
