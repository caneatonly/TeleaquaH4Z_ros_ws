/*
    Teleh4zGroundTestApp.cpp
*/

#include "Teleh4zGroundTestApp.h"

#include <SDL2/SDL.h>
#include <graphics/IMGUI.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

Teleh4zGroundTestApp::Teleh4zGroundTestApp(
    std::string dataDirPath,
    sf::RenderSettings s,
    sf::HelperSettings h,
    Teleh4zGroundTestManager* sim)
    : GraphicalSimulationApp("Teleh4z Ground Test", dataDirPath, s, h, sim)
    , manager_(sim)
    , gamepadConnected_(false)
    , gamepadControlEnabled_(false)
    , previousGamepadControlEnabled_(false)
    , gamepadAxisCount_(0)
    , gamepadButtonCount_(0)
    , lastGamepadTickMs_(0)
    , gamepadName_("not detected")
    , gamepadAxes_{}
    , gamepadButtons_{}
    , gamepadForwardCmd_(0.0)
    , gamepadStrafeCmd_(0.0)
    , gamepadVerticalCmd_(0.0)
    , gamepadYawRateCmd_(0.0)
{
}

namespace
{
sf::Scalar clampScalar(sf::Scalar v, sf::Scalar lo, sf::Scalar hi)
{
    return std::max(lo, std::min(hi, v));
}

sf::Scalar wrapPi(sf::Scalar angle)
{
    while (angle > M_PI) angle -= sf::Scalar(2.0 * M_PI);
    while (angle < -M_PI) angle += sf::Scalar(2.0 * M_PI);
    return angle;
}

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

void Teleh4zGroundTestApp::ProcessInputs()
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

    if (!gamepadConnected_) {
        gamepadAxisCount_ = 0;
        gamepadButtonCount_ = 0;
        gamepadName_ = "not detected";
        gamepadControlEnabled_ = false;
        previousGamepadControlEnabled_ = false;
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

    if (!gamepadControlEnabled_ || dt <= 0.0) {
        previousGamepadControlEnabled_ = gamepadControlEnabled_;
        return;
    }

    if (!previousGamepadControlEnabled_) {
        previousGamepadControlEnabled_ = true;
        return;
    }

    constexpr sf::Scalar maxHorizontalSpeed = 0.55;  // m/s target velocity
    constexpr sf::Scalar maxVerticalSpeed = 0.35;    // m/s target height rate
    constexpr sf::Scalar maxYawRate = 0.20;          // rad/s target yaw rate

    sf::Scalar leftX = applyGamepadDeadband(gamepadAxes_[0]);
    sf::Scalar leftY = applyGamepadDeadband(gamepadAxes_[1]);
    sf::Scalar rightX = applyGamepadDeadband(gamepadAxes_[3]);
    sf::Scalar rightY = applyGamepadDeadband(gamepadAxes_[4]);

    gamepadYawRateCmd_ = leftX * maxYawRate;
    gamepadVerticalCmd_ = -leftY * maxVerticalSpeed;
    gamepadForwardCmd_ = rightY * maxHorizontalSpeed;
    gamepadStrafeCmd_ = -rightX * maxHorizontalSpeed;

    sf::Vector3 euler = manager_->getRobotEuler();
    sf::Scalar yawRel = wrapPi(euler.z() - sf::Scalar(M_PI));
    sf::Scalar c = std::cos(yawRel);
    sf::Scalar s = std::sin(yawRel);
    sf::Scalar worldVx = c * gamepadForwardCmd_ - s * gamepadStrafeCmd_;
    sf::Scalar worldVy = s * gamepadForwardCmd_ + c * gamepadStrafeCmd_;

    sf::Scalar targetX = clampScalar(manager_->getTargetX() + worldVx * dt, -2.0, 2.0);
    sf::Scalar targetY = clampScalar(manager_->getTargetY() + worldVy * dt, -2.0, 2.0);
    sf::Scalar targetHeight = clampScalar(-manager_->getTargetAltitude() + gamepadVerticalCmd_ * dt, 0.0, 2.0);
    manager_->setTargetPosition(targetX, targetY, -targetHeight);
    manager_->setTargetYaw(wrapPi(manager_->getTargetYaw() + gamepadYawRateCmd_ * dt));
}

void Teleh4zGroundTestApp::DoHUD()
{
    GraphicalSimulationApp::DoHUD();

    char buf[256];
    const float left = 20.f;
    float top = 440.f;

    sf::Uid id;
    id.owner = 21;
    id.item = 0;

    getGUI()->DoPanel(left - 10.f, top, 255.f, 410.f);
    top += 7.f;
    getGUI()->DoLabel(left, top, "TELEH4Z GROUND");
    top += 20.f;

    std::vector<std::string> modes = {
        "ALT_ONLY",
        "ALT_ATTITUDE",
        "ALT_ATT_YAWRATE",
        "ALT_XY_DAMPING",
        "ALT_XY_YAW",
        "FULL_POSITION"
    };
    unsigned int mode = static_cast<unsigned int>(manager_->getControlMode());
    mode = getGUI()->DoComboBox(id, left, top, 240.f, modes, mode, "Control mode");
    if (mode > static_cast<unsigned int>(FlightControlMode::FULL_POSITION)) {
        mode = static_cast<unsigned int>(FlightControlMode::ALT_ATTITUDE_XY_DAMPING);
    }
    if (static_cast<FlightControlMode>(mode) != manager_->getControlMode()) {
        manager_->setControlMode(static_cast<FlightControlMode>(mode));
    }
    top += 50.f;

    id.item++;
    sf::Scalar targetX = getGUI()->DoSlider(id, left, top, 220.f, sf::Scalar(-2.0), sf::Scalar(2.0),
                                            manager_->getTargetX(), "Target X[m]", 2);
    top += 50.f;

    id.item++;
    sf::Scalar targetY = getGUI()->DoSlider(id, left, top, 220.f, sf::Scalar(-2.0), sf::Scalar(2.0),
                                            manager_->getTargetY(), "Target Y[m]", 2);
    top += 50.f;

    id.item++;
    sf::Scalar targetHeight = -manager_->getTargetAltitude();
    targetHeight = getGUI()->DoSlider(id, left, top, 220.f, sf::Scalar(0.0), sf::Scalar(2.0),
                                      targetHeight, "Target height[m]", 2);
    manager_->setTargetPosition(targetX, targetY, -targetHeight);
    top += 50.f;

    id.item++;
    const sf::Scalar radToDeg = sf::Scalar(180.0 / M_PI);
    sf::Scalar targetYawDeg = manager_->getTargetYaw() * radToDeg;
    sf::Scalar newTargetYawDeg = getGUI()->DoSlider(id, left, top, 220.f, sf::Scalar(-180.0), sf::Scalar(180.0),
                                                    targetYawDeg, "Target yaw[deg]", 1);
    if (std::abs(newTargetYawDeg - targetYawDeg) > sf::Scalar(1e-6)) {
        manager_->setTargetYaw(newTargetYawDeg / radToDeg);
    }
    top += 50.f;

    sf::Transform pose = manager_->getRobotPose();
    sf::Vector3 pos = pose.getOrigin();
    sf::Vector3 euler = manager_->getRobotEuler();

    std::snprintf(buf, sizeof(buf), "Mode: %s", manager_->getControlModeName());
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;

    std::snprintf(buf, sizeof(buf), "Target: % .2f  % .2f  % .2f m",
                  static_cast<float>(manager_->getTargetX()),
                  static_cast<float>(manager_->getTargetY()),
                  static_cast<float>(manager_->getTargetAltitude()));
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
    getGUI()->DoPanel(gamepadLeft - 10.f, gamepadTop, 185.f, 205.f);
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
}
