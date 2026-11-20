#include "Teleh4zZAxisOpenLoopThrustTestApp.h"
#include "Teleh4zZAxisOpenLoopThrustTestManager.h"

#include <core/ConsoleSimulationApp.h>
#include <utils/SystemUtil.hpp>

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

class OpenLoopConsoleApp : public sf::ConsoleSimulationApp
{
public:
    OpenLoopConsoleApp(std::string title, std::string dataDirPath,
                       Teleh4zZAxisOpenLoopThrustTestManager* manager)
        : ConsoleSimulationApp(std::move(title), std::move(dataDirPath), manager)
        , manager_(manager)
    {
    }

protected:
    void LoopInternal() override
    {
        if(manager_ && manager_->isFinished())
        {
            StopSimulation();
            Quit();
        }
        else
        {
            ConsoleSimulationApp::LoopInternal();
        }
    }

private:
    Teleh4zZAxisOpenLoopThrustTestManager* manager_;
};

OpenLoopThrustMode parseMode(const std::string& value)
{
    if(value == "actual_tsum")
        return OpenLoopThrustMode::ACTUAL_TSUM;
    if(value == "fixed_setpoint")
        return OpenLoopThrustMode::FIXED_SETPOINT;
    throw std::invalid_argument("Unknown thrust mode: " + value);
}

} // namespace

int main(int argc, const char* argv[])
{
    bool headless = false;
    OpenLoopThrustConfig config;

    for(int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        auto value = [&](const char* name) -> std::string {
            if(i + 1 >= argc)
                throw std::invalid_argument(std::string(name) + " requires a value");
            return argv[++i];
        };

        if(arg == "--headless") headless = true;
        else if(arg == "--duration") config.duration = std::stod(value("--duration"));
        else if(arg == "--z0") config.z0 = std::stod(value("--z0"));
        else if(arg == "--z-stop") config.zStop = std::stod(value("--z-stop"));
        else if(arg == "--t-sum") config.targetThrustSum = std::stod(value("--t-sum"));
        else if(arg == "--fixed-setpoint") config.fixedSetpoint = std::stod(value("--fixed-setpoint"));
        else if(arg == "--thrust-mode") config.thrustMode = parseMode(value("--thrust-mode"));
        else if(arg == "--output") config.outputPath = value("--output");
        else if(arg == "--wave-height") config.waveHeight = std::stod(value("--wave-height"));
        else throw std::invalid_argument("Unknown argument: " + arg);
    }

    Teleh4zZAxisOpenLoopThrustTestManager manager(200.0, config);
    manager.setRealtimeFactor(1.0);

    if(headless)
    {
        OpenLoopConsoleApp app("Teleh4z Z Axis Open Loop Thrust Test",
                               std::string(DATA_DIR_PATH), &manager);
        app.Run(true);
        return 0;
    }

    sf::RenderSettings render;
    render.windowW = 1600;
    render.windowH = 900;
    render.aa = sf::RenderQuality::MEDIUM;
    render.shadows = sf::RenderQuality::MEDIUM;
    render.ao = sf::RenderQuality::LOW;
    render.atmosphere = sf::RenderQuality::LOW;
    render.ocean = sf::RenderQuality::LOW;
    render.ssr = sf::RenderQuality::LOW;

    sf::HelperSettings helpers;
    helpers.showFluidDynamics = false;
    helpers.showCoordSys = false;
    helpers.showBulletDebugInfo = false;
    helpers.showSensors = false;
    helpers.showActuators = true;
    helpers.showForces = true;

    Teleh4zZAxisOpenLoopThrustTestApp app(std::string(DATA_DIR_PATH), render,
                                          helpers, &manager);
    app.Run();
    return 0;
}
