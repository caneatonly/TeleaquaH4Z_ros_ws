#include "Teleh4zStaticFreeSurfaceTestApp.h"
#include "Teleh4zStaticFreeSurfaceTestManager.h"

#include <graphics/IMGUI.h>
#include <cstdio>

Teleh4zStaticFreeSurfaceTestApp::Teleh4zStaticFreeSurfaceTestApp(
    std::string dataDirPath, sf::RenderSettings settings,
    sf::HelperSettings helpers, Teleh4zStaticFreeSurfaceTestManager* manager)
    : GraphicalSimulationApp("Teleh4z Static Free Surface Test",
                             dataDirPath, settings, helpers, manager),
      manager_(manager)
{
}

void Teleh4zStaticFreeSurfaceTestApp::DoHUD()
{
    GraphicalSimulationApp::DoHUD();
    if(!manager_)
        return;

    char text[256];
    getGUI()->DoPanel(10.f, 610.f, 300.f, 105.f);
    getGUI()->DoLabel(20.f, 620.f, "TELEH4Z STATIC FREE-SURFACE SWEEP");
    std::snprintf(text, sizeof(text), "pitch=%+.1f deg, z_ENU=%+.3f m",
                  static_cast<double>(manager_->getCurrentPitchDeg()),
                  static_cast<double>(manager_->getCurrentZEnu()));
    getGUI()->DoLabel(20.f, 642.f, text);
    std::snprintf(text, sizeof(text), "samples=%zu/%zu",
                  manager_->getCompletedSamples(), manager_->getTotalSamples());
    getGUI()->DoLabel(20.f, 664.f, text);
}
