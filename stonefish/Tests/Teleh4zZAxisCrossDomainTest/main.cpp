/*
    main.cpp
*/

#include "Teleh4zZAxisCrossDomainTestManager.h"
#include "Teleh4zZAxisCrossDomainTestApp.h"

#include <core/ConsoleSimulationApp.h>
#include <utils/SystemUtil.hpp>
#include <cstdlib>
#include <iostream>
#include <string>

int main(int argc, const char* argv[])
{
    setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);

    bool headless = false;
    double duration = 0.0;
    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--headless") {
            headless = true;
        } else if (arg == "--duration" && i + 1 < argc) {
            duration = std::stod(argv[++i]);
        }
    }
    if (duration > 0.0) {
        setenv("SF_AUTOTEST_DURATION", std::to_string(duration).c_str(), 1);
    } else if (const char* env = std::getenv("SF_AUTOTEST_DURATION")) {
        duration = std::stod(env);
    } else {
        duration = 25.0;
    }

    sf::RenderSettings s;
    s.windowW = 1600;
    s.windowH = 900;
    s.aa = sf::RenderQuality::MEDIUM;
    s.shadows = sf::RenderQuality::MEDIUM;
    s.ao = sf::RenderQuality::LOW;
    s.atmosphere = sf::RenderQuality::LOW;
    s.ocean = sf::RenderQuality::LOW;
    s.ssr = sf::RenderQuality::LOW;

    sf::HelperSettings h;
    h.showFluidDynamics = false;
    h.showCoordSys = false;
    h.showBulletDebugInfo = false;
    h.showSensors = false;
    h.showActuators = false;
    h.showForces = false;

    Teleh4zZAxisCrossDomainTestManager simulationManager(200.0);
    simulationManager.setRealtimeFactor(1.0);

    if (headless) {
        sf::ConsoleSimulationApp app("Teleh4z Z Axis Cross Domain Test", std::string(DATA_DIR_PATH), &simulationManager);
        std::cout << "========================================" << std::endl;
        std::cout << "Teleh4z Z Axis Cross Domain Test (headless)" << std::endl;
        std::cout << "Duration: " << duration << "s" << std::endl;
        std::cout << "========================================" << std::endl;
        app.Run(true);
        return 0;
    }

    Teleh4zZAxisCrossDomainTestApp app(std::string(DATA_DIR_PATH), s, h, &simulationManager);
    app.Run();
    return 0;
}
