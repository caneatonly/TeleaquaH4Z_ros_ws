#include "Teleh4zStaticFreeSurfaceTestApp.h"
#include "Teleh4zStaticFreeSurfaceTestManager.h"

#include <core/ConsoleSimulationApp.h>
#include <utils/SystemUtil.hpp>

#include <cstdlib>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace {

class StaticSweepConsoleApp : public sf::ConsoleSimulationApp
{
public:
    StaticSweepConsoleApp(std::string title, std::string dataDirPath,
                          Teleh4zStaticFreeSurfaceTestManager* manager)
        : ConsoleSimulationApp(std::move(title), std::move(dataDirPath), manager),
          manager_(manager) {}

protected:
    void LoopInternal() override
    {
        if(manager_->getCompletedSamples() >= manager_->getTotalSamples())
        {
            StopSimulation();
            Quit();
        }
        else
            ConsoleSimulationApp::LoopInternal();
    }

private:
    Teleh4zStaticFreeSurfaceTestManager* manager_;
};

std::vector<sf::Scalar> ParsePitches(const std::string& text)
{
    std::vector<sf::Scalar> values;
    std::stringstream stream(text);
    std::string item;
    while(std::getline(stream, item, ','))
        values.push_back(sf::Scalar(std::stod(item)));
    if(values.empty())
        throw std::invalid_argument("--pitch-deg requires a comma-separated list");
    return values;
}

} // namespace

int main(int argc, const char* argv[])
{
    bool headless = false;
    StaticSweepConfig config;
    for(int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        auto value = [&](const char* name) -> std::string {
            if(i + 1 >= argc)
                throw std::invalid_argument(std::string(name) + " requires a value");
            return argv[++i];
        };
        if(arg == "--headless") headless = true;
        else if(arg == "--z-start") config.zStart = std::stod(value("--z-start"));
        else if(arg == "--z-stop") config.zStop = std::stod(value("--z-stop"));
        else if(arg == "--z-step") config.zStep = std::stod(value("--z-step"));
        else if(arg == "--roll-deg") config.rollDeg = std::stod(value("--roll-deg"));
        else if(arg == "--pitch-deg") config.pitchDeg = ParsePitches(value("--pitch-deg"));
        else if(arg == "--yaw-deg") config.yawDeg = std::stod(value("--yaw-deg"));
        else if(arg == "--settle-steps") config.settleSteps = std::stoul(value("--settle-steps"));
        else if(arg == "--output") config.outputPath = value("--output");
        else throw std::invalid_argument("Unknown argument: " + arg);
    }

    Teleh4zStaticFreeSurfaceTestManager manager(200.0, config);
    manager.setRealtimeFactor(1.0);

    if(headless)
    {
        StaticSweepConsoleApp app("Teleh4z Static Free Surface Test",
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
    helpers.showFluidDynamics = true;
    helpers.showCoordSys = false;
    helpers.showBulletDebugInfo = false;
    helpers.showSensors = false;
    helpers.showActuators = true;
    helpers.showForces = true;

    Teleh4zStaticFreeSurfaceTestApp app(std::string(DATA_DIR_PATH), render,
                                        helpers, &manager);
    app.Run();
    return 0;
}
