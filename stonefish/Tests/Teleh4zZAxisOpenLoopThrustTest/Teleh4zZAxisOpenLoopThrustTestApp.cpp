#include "Teleh4zZAxisOpenLoopThrustTestApp.h"
#include "Teleh4zZAxisOpenLoopThrustTestManager.h"

#include <graphics/IMGUI.h>

#include <cstdio>

Teleh4zZAxisOpenLoopThrustTestApp::Teleh4zZAxisOpenLoopThrustTestApp(
    std::string dataDirPath,
    sf::RenderSettings settings,
    sf::HelperSettings helpers,
    Teleh4zZAxisOpenLoopThrustTestManager* manager)
    : GraphicalSimulationApp("Teleh4z Z Axis Open Loop Thrust Test",
                             dataDirPath, settings, helpers, manager),
      manager_(manager)
{
}

void Teleh4zZAxisOpenLoopThrustTestApp::ProcessInputs()
{
}

void Teleh4zZAxisOpenLoopThrustTestApp::DoHUD()
{
    GraphicalSimulationApp::DoHUD();
    if(!manager_)
        return;

    char text[256];
    const float left = 20.f;
    float top = 625.f;
    getGUI()->DoPanel(left - 10.f, top, 300.f, 150.f);
    top += 8.f;
    getGUI()->DoLabel(left, top, "TELEH4Z OPEN-LOOP Z THRUST");
    top += 20.f;

    std::snprintf(text, sizeof(text), "Mode: %s", manager_->getModeName());
    getGUI()->DoLabel(left, top, text);
    top += 16.f;
    std::snprintf(text, sizeof(text), "t=% .2f s  z=% .3f m",
                  static_cast<double>(manager_->getSimulationTime()),
                  static_cast<double>(manager_->getCsvZ()));
    getGUI()->DoLabel(left, top, text);
    top += 16.f;
    std::snprintf(text, sizeof(text), "T target/actual: % .3f / % .3f N",
                  static_cast<double>(manager_->getTargetThrustSum()),
                  static_cast<double>(manager_->getActualThrustSum()));
    getGUI()->DoLabel(left, top, text);
    top += 16.f;
    std::snprintf(text, sizeof(text), "Collective: % .4f",
                  static_cast<double>(manager_->getCollectiveSetpoint()));
    getGUI()->DoLabel(left, top, text);
}
