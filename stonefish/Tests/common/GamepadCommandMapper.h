/*
    GamepadCommandMapper.h
    Shared joystick-to-command mapping helpers for test applications.
*/

#ifndef __Tests_GamepadCommandMapper__
#define __Tests_GamepadCommandMapper__

#include <cstdint>
#include <vector>

struct GamepadCommand
{
    double forward;
    double turn;
};

class GamepadCommandMapper
{
public:
    GamepadCommandMapper();

    void setDeadzone(double deadzone);
    double getDeadzone() const;

    GamepadCommand mapLeftStick(const std::vector<int16_t>& axes) const;

private:
    double deadzone_;

    double normalizeAxis(int16_t value) const;
    double applyDeadzone(double value) const;
    double clamp(double value) const;
};

#endif
