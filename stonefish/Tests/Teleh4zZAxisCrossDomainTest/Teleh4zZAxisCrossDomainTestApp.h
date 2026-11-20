/*
    Teleh4zZAxisCrossDomainTestApp.h
*/

#ifndef __Teleh4zZAxisCrossDomainTestApp__
#define __Teleh4zZAxisCrossDomainTestApp__

#include <core/GraphicalSimulationApp.h>
#include "Teleh4zZAxisCrossDomainTestManager.h"

class Teleh4zZAxisCrossDomainTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zZAxisCrossDomainTestApp(std::string dataDirPath,
                                   sf::RenderSettings s,
                                   sf::HelperSettings h,
                                   Teleh4zZAxisCrossDomainTestManager* sim);

    void DoHUD() override;
    void ProcessInputs() override;

private:
    Teleh4zZAxisCrossDomainTestManager* manager_;
};

#endif
