/*
    main.cpp
    Entry point for Teleh4z test application.
*/

#include "Teleh4zTestManager.h"

#include <core/GraphicalSimulationApp.h>
#include <utils/SystemUtil.hpp>
#include <cfenv>
#include <cstdlib>

int main(int argc, const char* argv[])
{
    // 强制使用 NVIDIA GPU
    setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);

    //feenableexcept(FE_ALL_EXCEPT & ~FE_INEXACT);

    // Render settings
    sf::RenderSettings s;
    s.windowW = 1600;
    s.windowH = 900;
    s.aa = sf::RenderQuality::MEDIUM;
    s.shadows = sf::RenderQuality::MEDIUM;
    s.ao = sf::RenderQuality::LOW;
    s.atmosphere = sf::RenderQuality::LOW;
    s.ocean = sf::RenderQuality::LOW;
    s.ssr = sf::RenderQuality::LOW;

    // Helper settings
    sf::HelperSettings h;
    h.showFluidDynamics = false;
    h.showCoordSys = false;
    h.showBulletDebugInfo = false;
    h.showSensors = false;
    h.showActuators = false;
    h.showForces = false;

    // Create simulation manager (200 Hz update rate)
    Teleh4zTestManager simulationManager(200.0);
    simulationManager.setRealtimeFactor(1.0);

    // Create and run application - use DATA_DIR_PATH macro which includes trailing slash
    sf::GraphicalSimulationApp app("Teleh4z Test", std::string(DATA_DIR_PATH), s, h, &simulationManager);

    std::cout << "========================================" << std::endl;
    std::cout << "Teleh4z Water-Air Cross-Domain Robot Test" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Data path: " << DATA_DIR_PATH << std::endl;
    std::cout << "========================================" << std::endl;

    app.Run();

    return 0;
}