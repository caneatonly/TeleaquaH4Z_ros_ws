/*
    main.cpp
    Entry point for Teleh4z Xbox gamepad control test.
*/

#include "Teleh4zGamepadControlTestApp.h"
#include "Teleh4zGamepadControlTestManager.h"

#include <utils/SystemUtil.hpp>
#include <cstdlib>
#include <iostream>
#include <string>

void printHelp(const char* programName)
{
    std::cout << "Teleh4z Gamepad Control Test\n";
    std::cout << "============================\n\n";
    std::cout << "Usage: " << programName << " [options]\n\n";
    std::cout << "Options:\n";
    std::cout << "  --wave <height>      Wave height in meters (default: 0.3)\n";
    std::cout << "  --current <vel>      Current velocity in m/s (default: 0.0)\n";
    std::cout << "  --trial <num>        Trial number used in sea condition label (default: 1)\n";
    std::cout << "  --help               Show this help message\n\n";
    std::cout << "Controls:\n";
    std::cout << "  Xbox left stick Y    Forward/reverse thrust\n";
    std::cout << "  Xbox left stick X    Differential turn\n";
}

int main(int argc, char** argv)
{
    setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);

    double waveHeight = 0.3;
    double currentVel = 0.0;
    int trial = 1;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--help" || arg == "-h") {
            printHelp(argv[0]);
            return 0;
        }
        else if (arg == "--wave" && i + 1 < argc) {
            waveHeight = std::stod(argv[++i]);
        }
        else if (arg == "--current" && i + 1 < argc) {
            currentVel = std::stod(argv[++i]);
        }
        else if (arg == "--trial" && i + 1 < argc) {
            trial = std::stoi(argv[++i]);
        }
    }

    if (const char* env = std::getenv("SF_WAVE_HEIGHT")) {
        waveHeight = std::stod(env);
    }
    if (const char* env = std::getenv("SF_CURRENT_VEL")) {
        currentVel = std::stod(env);
    }
    if (const char* env = std::getenv("SF_TRIAL")) {
        trial = std::stoi(env);
    }

    std::cout << "========================================" << std::endl;
    std::cout << "Teleh4z Gamepad Control Test" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Configuration:" << std::endl;
    std::cout << "  Wave Height:    " << waveHeight << " m" << std::endl;
    std::cout << "  Current Vel:    " << currentVel << " m/s" << std::endl;
    std::cout << "  Trial Number:   " << trial << std::endl;
    std::cout << "  Mode:           Graphics + SDL joystick" << std::endl;
    std::cout << "Controls:" << std::endl;
    std::cout << "  Left stick Y:   forward/reverse" << std::endl;
    std::cout << "  Left stick X:   differential turn" << std::endl;
    std::cout << "========================================" << std::endl;

    SeaConditionConfig config(waveHeight, currentVel, 0.0, 20.0, 1025.0,
                              trial, 0.0, 0.0);

    sf::Scalar stepsPerSecond = 200.0;
    Teleh4zGamepadControlTestManager* manager = new Teleh4zGamepadControlTestManager(
        stepsPerSecond, config);

    sf::RenderSettings s;
    s.windowW = 1280;
    s.windowH = 720;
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
    h.showActuators = true;
    h.showForces = false;

    Teleh4zGamepadControlTestApp app(
        std::string(DATA_DIR_PATH),
        s, h, manager
    );

    app.Run();

    delete manager;
    std::cout << "\nTeleh4z gamepad control test finished." << std::endl;
    return 0;
}
