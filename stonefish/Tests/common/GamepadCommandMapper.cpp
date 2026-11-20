/*
    GamepadCommandMapper.cpp
*/

#include "GamepadCommandMapper.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr int kLeftStickXAxis = 0;
constexpr int kLeftStickYAxis = 1;
}

GamepadCommandMapper::GamepadCommandMapper()
    : deadzone_(0.15)
{
}

void GamepadCommandMapper::setDeadzone(double deadzone)
{
    deadzone_ = std::max(0.0, std::min(0.95, deadzone));
}

double GamepadCommandMapper::getDeadzone() const
{
    return deadzone_;
}

GamepadCommand GamepadCommandMapper::mapLeftStick(const std::vector<int16_t>& axes) const
{
    GamepadCommand command{0.0, 0.0};

    if (axes.size() > kLeftStickXAxis) {
        command.turn = applyDeadzone(normalizeAxis(axes[kLeftStickXAxis]));
    }
    if (axes.size() > kLeftStickYAxis) {
        command.forward = applyDeadzone(-normalizeAxis(axes[kLeftStickYAxis]));
    }

    return command;
}

double GamepadCommandMapper::normalizeAxis(int16_t value) const
{
    const double denominator = value < 0 ? 32768.0 : 32767.0;
    return clamp(static_cast<double>(value) / denominator);
}

double GamepadCommandMapper::applyDeadzone(double value) const
{
    const double magnitude = std::abs(value);
    if (magnitude <= deadzone_) {
        return 0.0;
    }

    const double scaled = (magnitude - deadzone_) / (1.0 - deadzone_);
    return clamp(std::copysign(scaled, value));
}

double GamepadCommandMapper::clamp(double value) const
{
    return std::max(-1.0, std::min(1.0, value));
}
