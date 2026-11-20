/*
    main.cpp
    Entry point for Teleh4z ground test demo.
*/

#include "Teleh4zOceanVelocityControlTestManager.h"
#include "Teleh4zOceanVelocityControlTestApp.h"

#include <core/ConsoleSimulationApp.h>
#include <utils/SystemUtil.hpp>
#include <cstdlib>
#include <iostream>
#include <string>
#include <cmath>

static bool parseControlMode(const std::string& value, FlightControlMode& mode)
{
    if (value == "ALT_ONLY" || value == "0") {
        mode = FlightControlMode::ALT_ONLY;
    } else if (value == "ALT_ATTITUDE" || value == "1") {
        mode = FlightControlMode::ALT_ATTITUDE;
    } else if (value == "ALT_ATTITUDE_YAWRATE" || value == "2") {
        mode = FlightControlMode::ALT_ATTITUDE_YAWRATE;
    } else if (value == "ALT_ATTITUDE_XY_DAMPING" || value == "3") {
        mode = FlightControlMode::ALT_ATTITUDE_XY_DAMPING;
    } else if (value == "ALT_ATTITUDE_XY_YAW" || value == "4") {
        mode = FlightControlMode::ALT_ATTITUDE_XY_YAW;
    } else if (value == "FULL_POSITION" || value == "5") {
        mode = FlightControlMode::FULL_POSITION;
    } else {
        return false;
    }
    return true;
}

int main(int argc, const char* argv[])
{
    // 强制使用 NVIDIA GPU
    setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);

    bool headless = false;
    double duration = 0.0;
    double targetHeight = -1.0;
    double targetX = 0.0;
    double targetY = 0.0;
    double targetYawDeg = 0.0;
    bool targetYawSet = false;
    bool modeSet = false;
    FlightControlMode mode = FlightControlMode::ALT_ATTITUDE_XY_YAW;

    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--headless") {
            headless = true;
        } else if (arg == "--duration" && i + 1 < argc) {
            duration = std::stod(argv[++i]);
        } else if (arg == "--target-height" && i + 1 < argc) {
            targetHeight = std::stod(argv[++i]);
        } else if (arg == "--target-x" && i + 1 < argc) {
            targetX = std::stod(argv[++i]);
        } else if (arg == "--target-y" && i + 1 < argc) {
            targetY = std::stod(argv[++i]);
        } else if (arg == "--target-yaw-deg" && i + 1 < argc) {
            targetYawDeg = std::stod(argv[++i]);
            targetYawSet = true;
        } else if (arg == "--control-mode" && i + 1 < argc) {
            std::string modeArg(argv[++i]);
            if (!parseControlMode(modeArg, mode)) {
                std::cerr << "Unknown control mode: " << modeArg << std::endl;
                return 1;
            }
            modeSet = true;
        }
    }

    if (duration > 0.0) {
        setenv("SF_AUTOTEST_DURATION", std::to_string(duration).c_str(), 1);
    }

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
    Teleh4zOceanVelocityControlTestManager simulationManager(200.0);
    simulationManager.setRealtimeFactor(1.0);

    if (targetHeight >= 0.0) {
        simulationManager.setTargetPosition(targetX, targetY, -targetHeight);
    } else {
        simulationManager.setTargetPosition(targetX, targetY, simulationManager.getTargetAltitude());
    }
    if (targetYawSet) {
        simulationManager.setTargetYaw(sf::Scalar(targetYawDeg * M_PI / 180.0));
    }
    if (modeSet) {
        simulationManager.setControlMode(mode);
    }

    // Create and run application
    if (headless) {
        sf::ConsoleSimulationApp app("Teleh4z Ocean Velocity Control Test", std::string(DATA_DIR_PATH), &simulationManager);

        std::cout << "========================================" << std::endl;
        std::cout << "Teleh4z Ocean Velocity Control Test Demo (headless)" << std::endl;
        std::cout << "========================================" << std::endl;
        std::cout << "Data path: " << DATA_DIR_PATH << std::endl;
        std::cout << "Duration: " << duration << "s" << std::endl;
        std::cout << "Target: x=" << targetX << "m y=" << targetY
                  << "m height=" << targetHeight << "m yaw=" << targetYawDeg << "deg" << std::endl;
        std::cout << "Control mode: " << simulationManager.getControlModeName() << std::endl;
        std::cout << "========================================" << std::endl;

        app.Run(true);
        return 0;
    }

    Teleh4zOceanVelocityControlTestApp app(std::string(DATA_DIR_PATH), s, h, &simulationManager);

    std::cout << "========================================" << std::endl;
    std::cout << "Teleh4z Ocean Velocity Control Test Demo" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Data path: " << DATA_DIR_PATH << std::endl;
    std::cout << "Ocean enabled - start folded on sea surface, deploy arms, then arm for takeoff" << std::endl;
    std::cout << "========================================" << std::endl;

    app.Run();

    return 0;
}
