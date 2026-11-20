/*
    Teleh4zGamepadControlTestApp.cpp
*/

#include "Teleh4zGamepadControlTestApp.h"

#include <SDL2/SDL.h>
#include <core/Console.h>
#include <graphics/IMGUI.h>
#include <algorithm>
#include <cstdio>
#include <vector>

Teleh4zGamepadControlTestApp::Teleh4zGamepadControlTestApp(
    std::string dataDirPath,
    sf::RenderSettings s,
    sf::HelperSettings h,
    Teleh4zGamepadControlTestManager* sim)
    : GraphicalSimulationApp("Teleh4z Gamepad Control Test", dataDirPath, s, h, sim)
    , manager_(sim)
    , mapper_()
    , reportedMissingJoystick_(false)
    , reportedJoystickReady_(false)
{
}

void Teleh4zGamepadControlTestApp::ProcessInputs()
{
    SDL_Joystick* joystick = getJoystick();
    if (joystick == nullptr || SDL_JoystickGetAttached(joystick) == SDL_FALSE) {
        manager_->setManualCommand(0.0, 0.0);
        if (!reportedMissingJoystick_) {
            cWarning("No joystick detected. Teleh4z thruster setpoints are held at zero.");
            reportedMissingJoystick_ = true;
        }
        return;
    }

    const int axisCount = SDL_JoystickNumAxes(joystick);
    std::vector<int16_t> axes(std::max(axisCount, 0));
    for (int i = 0; i < axisCount; ++i) {
        axes[static_cast<size_t>(i)] = SDL_JoystickGetAxis(joystick, i);
    }

    GamepadCommand command = mapper_.mapLeftStick(axes);
    manager_->setManualCommand(command.forward, command.turn);

    if (!reportedJoystickReady_) {
        cInfo("Joystick ready. Left stick Y controls forward/reverse, left stick X controls differential turn.");
        reportedJoystickReady_ = true;
    }
}

void Teleh4zGamepadControlTestApp::DoHUD()
{
    GraphicalSimulationApp::DoHUD();

    char buf[256];
    const float left = 187.f;
    float top = 10.f;

    sf::Uid id;
    id.owner = 20;
    id.item = 0;
    getGUI()->DoPanel(left - 10.f, top, 210.f, 82.f);
    top += 7.f;
    getGUI()->DoLabel(left, top, "GAMEPAD CONTROL");
    top += 18.f;

    std::snprintf(buf, sizeof(buf), "Left setpoint: %1.2f", static_cast<float>(manager_->getLeftThrusterSetpoint()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Right setpoint: %1.2f", static_cast<float>(manager_->getRightThrusterSetpoint()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    getGUI()->DoLabel(left, top, getJoystick() ? "Joystick: connected" : "Joystick: not detected");
}
