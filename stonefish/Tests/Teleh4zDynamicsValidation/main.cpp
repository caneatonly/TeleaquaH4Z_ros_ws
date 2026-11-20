/*
    main.cpp
    Entry point for Teleh4z dynamics validation experiment.

    Usage:
        ./teleh4z_dynamics_validation [options]

    Options:
        --wave <height>      Wave height in meters (default: 0.0)
        --current <vel>      Current velocity in m/s (default: 0.0)
        --duration <sec>     Logging duration in seconds (default: 60.0)
        --trial <num>        Trial number (default: 1)
        --rate <hz>          Sampling rate in Hz (default: 20.0)
        --output <dir>       Output directory (default: ./dynamics_data)
        --headless           Run without graphics (console mode)
        --help               Show this help message

    Environment variables:
        SF_WAVE_HEIGHT       Wave height (overrides --wave)
        SF_CURRENT_VEL       Current velocity (overrides --current)
        SF_DURATION          Duration (overrides --duration)
        SF_TRIAL             Trial number (overrides --trial)
        SF_SAMPLING_RATE     Sampling rate (overrides --rate)
        SF_OUTPUT_DIR        Output directory (overrides --output)
*/

#include "DynamicsValidationTestManager.h"

#include <core/GraphicalSimulationApp.h>
#include <core/ConsoleSimulationApp.h>
#include <utils/SystemUtil.hpp>
#include <iostream>
#include <string>
#include <cstdlib>
#include <cfenv>

void printHelp(const char* programName)
{
    std::cout << "Teleh4z Dynamics Validation Experiment\n";
    std::cout << "======================================\n\n";
    std::cout << "Usage: " << programName << " [options]\n\n";
    std::cout << "Options:\n";
    std::cout << "  --wave <height>      Wave height in meters (default: 0.0)\n";
    std::cout << "  --current <vel>      Current velocity in m/s (default: 0.0)\n";
    std::cout << "  --duration <sec>     Logging duration in seconds (default: 60.0)\n";
    std::cout << "  --trial <num>        Trial number (default: 1)\n";
    std::cout << "  --rate <hz>          Sampling rate in Hz (default: 20.0)\n";
    std::cout << "  --output <dir>       Output directory (default: ./dynamics_data)\n";
    std::cout << "  --headless           Run without graphics (console mode)\n";
    std::cout << "  --help               Show this help message\n\n";
    std::cout << "Environment variables (override command line options):\n";
    std::cout << "  SF_WAVE_HEIGHT       Wave height\n";
    std::cout << "  SF_CURRENT_VEL       Current velocity\n";
    std::cout << "  SF_DURATION          Duration\n";
    std::cout << "  SF_TRIAL             Trial number\n";
    std::cout << "  SF_SAMPLING_RATE     Sampling rate\n";
    std::cout << "  SF_OUTPUT_DIR        Output directory\n";
}

int main(int argc, char** argv)
{
    // 强制使用 NVIDIA GPU
    setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);

    // Default configuration
    double waveHeight = 0.0;
    double currentVel = 0.0;
    double duration = 60.0;
    int trial = 1;
    double samplingRate = 20.0;
    std::string outputDir = "/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/data";
    bool headless = false;

    // Parse command line arguments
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
        else if (arg == "--duration" && i + 1 < argc) {
            duration = std::stod(argv[++i]);
        }
        else if (arg == "--trial" && i + 1 < argc) {
            trial = std::stoi(argv[++i]);
        }
        else if (arg == "--rate" && i + 1 < argc) {
            samplingRate = std::stod(argv[++i]);
        }
        else if (arg == "--output" && i + 1 < argc) {
            outputDir = argv[++i];
        }
        else if (arg == "--headless") {
            headless = true;
        }
    }

    // Override with environment variables if set
    if (const char* env = std::getenv("SF_WAVE_HEIGHT")) {
        waveHeight = std::stod(env);
    }
    if (const char* env = std::getenv("SF_CURRENT_VEL")) {
        currentVel = std::stod(env);
    }
    if (const char* env = std::getenv("SF_DURATION")) {
        duration = std::stod(env);
    }
    if (const char* env = std::getenv("SF_TRIAL")) {
        trial = std::stoi(env);
    }
    if (const char* env = std::getenv("SF_SAMPLING_RATE")) {
        samplingRate = std::stod(env);
    }
    if (const char* env = std::getenv("SF_OUTPUT_DIR")) {
        outputDir = env;
    }

    // Print configuration
    std::cout << "========================================" << std::endl;
    std::cout << "Teleh4z Dynamics Validation Experiment" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Configuration:" << std::endl;
    std::cout << "  Wave Height:    " << waveHeight << " m" << std::endl;
    std::cout << "  Current Vel:    " << currentVel << " m/s" << std::endl;
    std::cout << "  Duration:       " << duration << " s" << std::endl;
    std::cout << "  Trial Number:   " << trial << std::endl;
    std::cout << "  Sampling Rate:  " << samplingRate << " Hz" << std::endl;
    std::cout << "  Output Dir:     " << outputDir << std::endl;
    std::cout << "  Mode:           " << (headless ? "Headless (Console)" : "Graphics") << std::endl;
    std::cout << "========================================" << std::endl;

    // Create sea condition configuration
    SeaConditionConfig config(waveHeight, currentVel, 0.0, 20.0, 1025.0,
                              trial, duration, samplingRate);

    // Create simulation manager
    sf::Scalar stepsPerSecond = 200.0;  // Physics update rate
    DynamicsValidationTestManager* manager = new DynamicsValidationTestManager(
        stepsPerSecond, config, outputDir);

    if (headless) {
        // Console mode - use ConsoleSimulationApp
        std::cout << "\nRunning in console (headless) mode..." << std::endl;

        sf::ConsoleSimulationApp app(
            "Teleh4z Dynamics Validation",
            std::string(DATA_DIR_PATH),
            manager
        );

        // Run with auto-start enabled
        // The simulation will automatically stop when logging is complete
        app.Run(true);

        std::cout << "\nSimulation complete!" << std::endl;
        std::cout << "Total data points: " << manager->getDataPointCount() << std::endl;
        std::cout << "Data saved to: " << outputDir << std::endl;
    }
    else {
        // Graphics mode - use GraphicalSimulationApp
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
        h.showActuators = false;
        h.showForces = false;

        sf::GraphicalSimulationApp app(
            "Teleh4z Dynamics Validation",
            std::string(DATA_DIR_PATH),
            s, h, manager
        );

        std::cout << "\nStarting graphical simulation..." << std::endl;
        std::cout << "Close window to exit after logging completes." << std::endl;

        app.Run();
    }

    delete manager;

    std::cout << "\nExperiment finished." << std::endl;
    return 0;
}
