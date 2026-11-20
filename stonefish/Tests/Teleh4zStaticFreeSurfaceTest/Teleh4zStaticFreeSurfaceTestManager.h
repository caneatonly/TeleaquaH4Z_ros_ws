#ifndef __Teleh4zStaticFreeSurfaceTestManager__
#define __Teleh4zStaticFreeSurfaceTestManager__

#include <core/SimulationManager.h>
#include <core/FeatherstoneRobot.h>
#include <entities/solids/Compound.h>
#include <actuators/HybridPropellerManager.h>

#include <fstream>
#include <string>
#include <vector>

struct StaticSweepConfig
{
    sf::Scalar zStart{-1.0};
    sf::Scalar zStop{1.0};
    sf::Scalar zStep{0.01};
    sf::Scalar rollDeg{0.0};
    std::vector<sf::Scalar> pitchDeg{0.0, 10.0, -10.0};
    sf::Scalar yawDeg{0.0};
    unsigned int settleSteps{3};
    std::string outputPath;
};

class Teleh4zStaticFreeSurfaceTestManager : public sf::SimulationManager
{
public:
    Teleh4zStaticFreeSurfaceTestManager(sf::Scalar stepsPerSecond,
                                        StaticSweepConfig config);
    ~Teleh4zStaticFreeSurfaceTestManager() override;

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    sf::Scalar getCurrentZEnu() const;
    sf::Scalar getCurrentPitchDeg() const;
    std::size_t getCompletedSamples() const { return completedSamples_; }
    std::size_t getTotalSamples() const;

private:
    void forceCurrentPose();
    void advancePoint();
    void writeCurrentRow();
    void openCsv();
    void closeCsv();
    sf::Transform desiredPose() const;

    StaticSweepConfig config_;
    sf::Compound* baseLink_{nullptr};
    sf::SolidEntity* armLeft_{nullptr};
    sf::SolidEntity* armRight_{nullptr};
    sf::FeatherstoneRobot* robot_{nullptr};
    std::vector<sf::SolidEntity*> buoyantBodies_;
    std::vector<sf::HybridPropellerManager*> props_;
    std::ofstream csv_;
    std::size_t pitchIndex_{0};
    std::size_t zIndex_{0};
    std::size_t zCount_{0};
    std::size_t completedSamples_{0};
    unsigned int settledSteps_{0};
    bool finished_{false};

    static constexpr sf::Scalar PROPELLER_DIAMETER = 0.1;
};

#endif
