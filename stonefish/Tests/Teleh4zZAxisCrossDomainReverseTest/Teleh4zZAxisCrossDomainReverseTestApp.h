/*
    Teleh4zZAxisCrossDomainReverseTestApp.h
*/

#ifndef __Teleh4zZAxisCrossDomainReverseTestApp__
#define __Teleh4zZAxisCrossDomainReverseTestApp__

#include <core/GraphicalSimulationApp.h>
#include "Teleh4zZAxisCrossDomainReverseTestManager.h"

class Teleh4zZAxisCrossDomainReverseTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zZAxisCrossDomainReverseTestApp(std::string dataDirPath,
                                          sf::RenderSettings s,
                                          sf::HelperSettings h,
                                          Teleh4zZAxisCrossDomainReverseTestManager* sim);

    void DoHUD() override;
    void ProcessInputs() override;

private:
    Teleh4zZAxisCrossDomainReverseTestManager* manager_;
};

#endif
