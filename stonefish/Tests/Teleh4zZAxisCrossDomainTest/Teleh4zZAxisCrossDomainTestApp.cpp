/*
    Teleh4zZAxisCrossDomainTestApp.cpp
*/

#include "Teleh4zZAxisCrossDomainTestApp.h"

#include <graphics/IMGUI.h>
#include <cmath>
#include <cstdio>

Teleh4zZAxisCrossDomainTestApp::Teleh4zZAxisCrossDomainTestApp(
    std::string dataDirPath,
    sf::RenderSettings s,
    sf::HelperSettings h,
    Teleh4zZAxisCrossDomainTestManager* sim)
    : GraphicalSimulationApp("Teleh4z Z Axis Cross Domain Test", dataDirPath, s, h, sim)
    , manager_(sim)
{
}

void Teleh4zZAxisCrossDomainTestApp::ProcessInputs()
{
}

void Teleh4zZAxisCrossDomainTestApp::DoHUD()
{
    GraphicalSimulationApp::DoHUD();
    if (!manager_) return;

    char buf[256];
    const float left = 20.f;
    float top = 625.f;
    getGUI()->DoPanel(left - 10.f, top, 245.f, 166.f);
    top += 7.f;
    getGUI()->DoLabel(left, top, "TELEH4Z Z CROSS DOMAIN");
    top += 20.f;

    sf::Vector3 pos = manager_->getRobotPose().getOrigin();
    sf::Vector3 vel = manager_->getRobotLinearVelocity();
    sf::Vector3 euler = manager_->getRobotEuler();
    const sf::Scalar radToDeg = sf::Scalar(180.0 / M_PI);

    std::snprintf(buf, sizeof(buf), "State: %s", manager_->getMissionStateName());
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;
    std::snprintf(buf, sizeof(buf), "Throttle: % .3f", static_cast<float>(manager_->getLastThrottle()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;
    std::snprintf(buf, sizeof(buf), "Target Z: % .2f", static_cast<float>(manager_->getTargetZ()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;
    std::snprintf(buf, sizeof(buf), "Pos: % .2f % .2f % .2f",
                  static_cast<float>(pos.x()), static_cast<float>(pos.y()), static_cast<float>(pos.z()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;
    std::snprintf(buf, sizeof(buf), "Vel: % .2f % .2f % .2f",
                  static_cast<float>(vel.x()), static_cast<float>(vel.y()), static_cast<float>(vel.z()));
    getGUI()->DoLabel(left, top, buf);
    top += 16.f;
    std::snprintf(buf, sizeof(buf), "RPY: % .1f % .1f % .1f deg",
                  static_cast<float>(euler.x() * radToDeg),
                  static_cast<float>(euler.y() * radToDeg),
                  static_cast<float>(euler.z() * radToDeg));
    getGUI()->DoLabel(left, top, buf);
}
