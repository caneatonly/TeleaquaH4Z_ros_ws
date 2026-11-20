#ifndef __Teleh4zStaticFreeSurfaceTestApp__
#define __Teleh4zStaticFreeSurfaceTestApp__

#include <core/GraphicalSimulationApp.h>

class Teleh4zStaticFreeSurfaceTestManager;

class Teleh4zStaticFreeSurfaceTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zStaticFreeSurfaceTestApp(std::string dataDirPath,
                                    sf::RenderSettings settings,
                                    sf::HelperSettings helpers,
                                    Teleh4zStaticFreeSurfaceTestManager* manager);
    void ProcessInputs() override {}
    void DoHUD() override;

private:
    Teleh4zStaticFreeSurfaceTestManager* manager_;
};

#endif
