#ifndef MOVE_AND_SCAN_MODE_HH
#define MOVE_AND_SCAN_MODE_HH

#include "mode.hh"

// The GUI's old Move & Scan ({"cmd": "move_and_scan", "angle": 90}): turn
// to a heading, take one scan and add it to the map. Tells modeEnded() when
// done.
class MoveAndScanMode : public Mode
{
public:
    using Mode::Mode;

    void start(double targetYaw);
    void step() override;
    std::string describe() const override;

private:
    enum class Step { TURN, WAIT_FOR_TURN, WAIT_FOR_SCAN };

    Step step_ = Step::TURN;
    double turnTargetYaw = 0.0;
};

// MOVE_FORWARD: nothing starts it at the moment, and it doesn't move.
class MoveForwardMode : public Mode
{
public:
    using Mode::Mode;

    void start() { announced = false; }
    void step() override;
    std::string describe() const override { return "Moving forward"; }

private:
    bool announced = false;
};

#endif
