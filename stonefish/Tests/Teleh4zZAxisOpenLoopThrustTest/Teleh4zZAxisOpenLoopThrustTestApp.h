#ifndef __Teleh4zZAxisOpenLoopThrustTestApp__
#define __Teleh4zZAxisOpenLoopThrustTestApp__

#include <core/GraphicalSimulationApp.h>

class Teleh4zZAxisOpenLoopThrustTestManager;

class Teleh4zZAxisOpenLoopThrustTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zZAxisOpenLoopThrustTestApp(std::string dataDirPath,
                                      sf::RenderSettings settings,
                                      sf::HelperSettings helpers,
                                      Teleh4zZAxisOpenLoopThrustTestManager* manager);

    void ProcessInputs() override;
    void DoHUD() override;

private:
    Teleh4zZAxisOpenLoopThrustTestManager* manager_;
};

#endif
