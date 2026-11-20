/*
    Teleh4zOceanVelocityControlTestApp.cpp
*/

#include "Teleh4zOceanVelocityControlTestApp.h"

#include <SDL2/SDL.h>
#include <graphics/IMGUI.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

Teleh4zOceanVelocityControlTestApp::Teleh4zOceanVelocityControlTestApp(
    std::string dataDirPath,
    sf::RenderSettings s,
    sf::HelperSettings h,
    Teleh4zOceanVelocityControlTestManager* sim)
    : GraphicalSimulationApp("Teleh4z Ocean Velocity Control Test", dataDirPath, s, h, sim)
    , manager_(sim)
    , gamepadConnected_(false)
    , gamepadControlEnabled_(true)
    , previousGamepadControlEnabled_(false)
    , gamepadAxisCount_(0)
    , gamepadButtonCount_(0)
    , lastGamepadTickMs_(0)
    , gamepadName_("not detected")
    , gamepadAxes_{}
    , gamepadButtons_{}
    , previousGamepadButtons_{}
    , gamepadForwardCmd_(0.0)
    , gamepadStrafeCmd_(0.0)
    , gamepadVerticalCmd_(0.0)
    , gamepadYawRateCmd_(0.0)
    , gamepadMarineTurnCmd_(0.0)
{
}

namespace
{
sf::Scalar applyGamepadDeadband(sf::Scalar value)
{
    constexpr sf::Scalar deadband = 0.12;
    if (std::abs(value) < deadband) {
        return 0.0;
    }
    sf::Scalar sign = value >= 0.0 ? 1.0 : -1.0;
    return sign * (std::abs(value) - deadband) / (sf::Scalar(1.0) - deadband);
}
}

void Teleh4zOceanVelocityControlTestApp::ProcessInputs()
{
    uint32_t now = SDL_GetTicks();
    sf::Scalar dt = 0.0;
    if (lastGamepadTickMs_ != 0 && now > lastGamepadTickMs_) {
        dt = sf::Scalar(now - lastGamepadTickMs_) / sf::Scalar(1000.0);
    }
    lastGamepadTickMs_ = now;

    SDL_Joystick* joystick = getJoystick();
    gamepadConnected_ = joystick != nullptr && SDL_JoystickGetAttached(joystick) == SDL_TRUE;
    gamepadAxes_.fill(0.0);
    gamepadButtons_.fill(false);
    gamepadForwardCmd_ = 0.0;
    gamepadStrafeCmd_ = 0.0;
    gamepadVerticalCmd_ = 0.0;
    gamepadYawRateCmd_ = 0.0;
    gamepadMarineTurnCmd_ = 0.0;

    if (!gamepadConnected_) {
        gamepadAxisCount_ = 0;
        gamepadButtonCount_ = 0;
        gamepadName_ = "not detected";
        gamepadControlEnabled_ = false;
        previousGamepadControlEnabled_ = false;
        previousGamepadButtons_.fill(false);
        manager_->setVelocityCommand(0.0, 0.0, 0.0, 0.0);
        manager_->setMarineCommand(0.0, 0.0);
        return;
    }

    const char* name = SDL_JoystickName(joystick);
    gamepadName_ = name != nullptr ? name : "connected";
    gamepadAxisCount_ = SDL_JoystickNumAxes(joystick);
    gamepadButtonCount_ = SDL_JoystickNumButtons(joystick);

    const int axesToRead = std::min(gamepadAxisCount_, static_cast<int>(gamepadAxes_.size()));
    for (int i = 0; i < axesToRead; ++i) {
        gamepadAxes_[static_cast<size_t>(i)] =
            static_cast<sf::Scalar>(SDL_JoystickGetAxis(joystick, i)) / sf::Scalar(32767.0);
    }

    const int buttonsToRead = std::min(gamepadButtonCount_, static_cast<int>(gamepadButtons_.size()));
    for (int i = 0; i < buttonsToRead; ++i) {
        gamepadButtons_[static_cast<size_t>(i)] = SDL_JoystickGetButton(joystick, i) != 0;
    }

    // Kill switch & arm fold edge detection (works even without gamepad control enabled)
    constexpr int KILL_BUTTON = 4;
    constexpr int FOLD_BUTTON = 5;
    constexpr int MODE_BUTTON = 3;

    auto pressedThisFrame = [this](int button) {
        return button >= 0
            && button < static_cast<int>(gamepadButtons_.size())
            && gamepadButtons_[button]
            && !previousGamepadButtons_[button];
    };

    if (pressedThisFrame(KILL_BUTTON)) {
        manager_->toggleManualKill();
    }

    if (pressedThisFrame(FOLD_BUTTON)) {
        manager_->requestArmFoldToggle();
    }

    if (pressedThisFrame(MODE_BUTTON)) {
        const VehicleMode nextMode = manager_->getVehicleMode() == VehicleMode::FLIGHT
            ? VehicleMode::MARINE
            : VehicleMode::FLIGHT;
        manager_->requestVehicleMode(nextMode);
    }

    previousGamepadButtons_ = gamepadButtons_;

    if (!gamepadControlEnabled_ || dt <= 0.0) {
        previousGamepadControlEnabled_ = gamepadControlEnabled_;
        manager_->setVelocityCommand(0.0, 0.0, 0.0, 0.0);
        manager_->setMarineCommand(0.0, 0.0);
        return;
    }

    if (!previousGamepadControlEnabled_) {
        previousGamepadControlEnabled_ = true;
        manager_->setVelocityCommand(0.0, 0.0, 0.0, 0.0);
        manager_->setMarineCommand(0.0, 0.0);
        return;
    }

    constexpr sf::Scalar maxHorizontalSpeed = 0.80;  // m/s target velocity
    constexpr sf::Scalar maxVerticalSpeed = 0.35;    // m/s target height rate
    constexpr sf::Scalar maxYawRate = 0.45;          // rad/s target yaw rate

    sf::Scalar leftX = applyGamepadDeadband(gamepadAxes_[0]);
    sf::Scalar leftY = applyGamepadDeadband(gamepadAxes_[1]);
    sf::Scalar rightX = applyGamepadDeadband(gamepadAxes_[3]);
    sf::Scalar rightY = applyGamepadDeadband(gamepadAxes_[4]);

    if (manager_->getVehicleMode() == VehicleMode::MARINE) {
        gamepadForwardCmd_ = -leftY;
        gamepadMarineTurnCmd_ = leftX;
        manager_->setVelocityCommand(0.0, 0.0, 0.0, 0.0);
        manager_->setMarineCommand(gamepadForwardCmd_, gamepadMarineTurnCmd_);
    } else {
        gamepadYawRateCmd_ = leftX * maxYawRate;
        gamepadVerticalCmd_ = -leftY * maxVerticalSpeed;
        gamepadForwardCmd_ = rightY * maxHorizontalSpeed;
        gamepadStrafeCmd_ = -rightX * maxHorizontalSpeed;
        manager_->setMarineCommand(0.0, 0.0);
        manager_->setVelocityCommand(gamepadForwardCmd_, gamepadStrafeCmd_, gamepadVerticalCmd_, gamepadYawRateCmd_);
    }
}

void Teleh4zOceanVelocityControlTestApp::DoHUD()
{
    GraphicalSimulationApp::DoHUD();

    char buf[256];
    const float left = 20.f;
    float top = 625.f;

    getGUI()->DoPanel(left - 10.f, top, 225.f, 220.f);
    top += 7.f;
    getGUI()->DoLabel(left, top, "TELEH4Z VELOCITY");
    top += 20.f;

    const sf::Scalar radToDeg = sf::Scalar(180.0 / M_PI);
    sf::Transform pose = manager_->getRobotPose();
    sf::Vector3 pos = pose.getOrigin();
    sf::Vector3 euler = manager_->getRobotEuler();
    sf::Vector3 linearVel = manager_->getRobotLinearVelocity();

    std::snprintf(buf, sizeof(buf), "Mode: %s", manager_->getVehicleModeName());
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Cmd body: % .2f % .2f % .2f",
                  static_cast<float>(manager_->getCommandForward()),
                  static_cast<float>(manager_->getCommandRight()),
                  static_cast<float>(manager_->getCommandVertical()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Cmd yawRate: % .2f rad/s",
                  static_cast<float>(manager_->getCommandYawRate()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Velocity: % .2f  % .2f  % .2f m/s",
                  static_cast<float>(linearVel.x()),
                  static_cast<float>(linearVel.y()),
                  static_cast<float>(linearVel.z()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Position: % .2f  % .2f  % .2f m",
                  static_cast<float>(pos.x()), static_cast<float>(pos.y()), static_cast<float>(pos.z()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Height: % .2f m", static_cast<float>(-pos.z()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Roll:  % .1f deg", static_cast<float>(euler.x() * radToDeg));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Pitch: % .1f deg", static_cast<float>(euler.y() * radToDeg));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Yaw:   % .1f deg", static_cast<float>(euler.z() * radToDeg));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Attitude D: %s", manager_->getAttitudeDSourceName());
    getGUI()->DoLabel(left, top, buf);

    const float gamepadLeft = left + 167.f;
    float gamepadTop = 10.f;
    getGUI()->DoPanel(gamepadLeft - 10.f, gamepadTop, 185.f, 265.f);
    gamepadTop += 7.f;
    getGUI()->DoLabel(gamepadLeft, gamepadTop, "GAMEPAD MONITOR");
    gamepadTop += 18.f;

    sf::Uid gamepadId;
    gamepadId.owner = 22;
    gamepadId.item = 0;
    gamepadControlEnabled_ = getGUI()->DoCheckBox(gamepadId, gamepadLeft, gamepadTop, 150.f,
                                                  gamepadControlEnabled_, "Gamepad control");
    gamepadTop += 24.f;

    std::snprintf(buf, sizeof(buf), "State: %s", gamepadConnected_ ? "connected" : "not detected");
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Control: %s", gamepadControlEnabled_ ? "ON" : "OFF");
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Axes/buttons: %d / %d", gamepadAxisCount_, gamepadButtonCount_);
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "A0 %.2f  A1 %.2f  A2 %.2f",
                  static_cast<float>(gamepadAxes_[0]),
                  static_cast<float>(gamepadAxes_[1]),
                  static_cast<float>(gamepadAxes_[2]));
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "A3 %.2f  A4 %.2f  A5 %.2f",
                  static_cast<float>(gamepadAxes_[3]),
                  static_cast<float>(gamepadAxes_[4]),
                  static_cast<float>(gamepadAxes_[5]));
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Buttons: %d%d%d%d %d%d%d%d",
                  gamepadButtons_[0] ? 1 : 0,
                  gamepadButtons_[1] ? 1 : 0,
                  gamepadButtons_[2] ? 1 : 0,
                  gamepadButtons_[3] ? 1 : 0,
                  gamepadButtons_[4] ? 1 : 0,
                  gamepadButtons_[5] ? 1 : 0,
                  gamepadButtons_[6] ? 1 : 0,
                  gamepadButtons_[7] ? 1 : 0);
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Cmd XY: % .2f % .2f",
                  static_cast<float>(gamepadForwardCmd_),
                  static_cast<float>(gamepadStrafeCmd_));
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Cmd Z/Yaw: % .2f % .2f",
                  static_cast<float>(gamepadVerticalCmd_),
                  static_cast<float>(gamepadYawRateCmd_));
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Marine: % .2f % .2f",
                  static_cast<float>(manager_->getMarineLeftSetpoint()),
                  static_cast<float>(manager_->getMarineRightSetpoint()));
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Kill: %s", manager_->isKilled() ? "ON" : "OFF");
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
    gamepadTop += 16.f;

    std::snprintf(buf, sizeof(buf), "Arms: %s", manager_->areArmsFolded() ? "FOLDED" : "DEPLOYED");
    getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
}
