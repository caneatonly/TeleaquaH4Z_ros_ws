#ifndef __Teleh4zZAxisOpenLoopThrustTestManager__
#define __Teleh4zZAxisOpenLoopThrustTestManager__

#include <core/SimulationManager.h>
#include <core/FeatherstoneRobot.h>
#include <entities/solids/Compound.h>
#include <actuators/HybridPropellerManager.h>

#include <fstream>
#include <string>
#include <vector>

enum class OpenLoopThrustMode
{
    ACTUAL_TSUM,
    FIXED_SETPOINT
};

struct OpenLoopThrustConfig
{
    sf::Scalar z0{-1.0};
    sf::Scalar zStop{0.7};
    sf::Scalar duration{20.0};
    sf::Scalar targetThrustSum{18.0};
    sf::Scalar fixedSetpoint{-0.15};
    sf::Scalar waveHeight{0.0};
    OpenLoopThrustMode thrustMode{OpenLoopThrustMode::ACTUAL_TSUM};
    std::string outputPath;
};

class Teleh4zZAxisOpenLoopThrustTestManager : public sf::SimulationManager
{
public:
    Teleh4zZAxisOpenLoopThrustTestManager(sf::Scalar stepsPerSecond,
                                          OpenLoopThrustConfig config);
    ~Teleh4zZAxisOpenLoopThrustTestManager() override;

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    sf::Transform getRobotPose() const;
    sf::Vector3 getRobotEuler() const;
    sf::Vector3 getRobotLinearVelocity() const { return lastLinearVelocity_; }
    sf::Scalar getSimulationTime() const { return simulationTime_; }
    sf::Scalar getCsvZ() const { return lastCsvZ_; }
    sf::Scalar getTargetThrustSum() const { return config_.targetThrustSum; }
    sf::Scalar getActualThrustSum() const { return lastThrustSumAbs_; }
    sf::Scalar getCollectiveSetpoint() const { return collectiveSetpoint_; }
    bool isFinished() const { return finished_; }
    const char* getModeName() const;

private:
    void constrainToZAxis(sf::Transform& pose, sf::Vector3& linearVel);
    void updateOpenLoopCommand();
    void openCsv();
    void closeCsv();
    void logCsvRow(sf::Scalar dt,
                   const sf::Vector3& pos,
                   const sf::Vector3& euler,
                   const sf::Vector3& linearVel,
                   const sf::Vector3& angularVel);
    void stopExperiment(const char* reason);

    static sf::Scalar clampScalar(sf::Scalar value, sf::Scalar lo, sf::Scalar hi);
    static sf::Vector3 quatToEuler(const sf::Quaternion& q);
    sf::Vector3 modelEulerToRobotEuler(const sf::Vector3& modelEuler) const;
    sf::Transform lockedPoseForWorldZ(sf::Scalar worldZ) const;

    OpenLoopThrustConfig config_;
    sf::Compound* baseLink_{nullptr};
    sf::SolidEntity* armLeft_{nullptr};
    sf::SolidEntity* armRight_{nullptr};
    sf::FeatherstoneRobot* robot_{nullptr};
    std::vector<sf::SolidEntity*> buoyantBodies_;
    std::vector<sf::HybridPropellerManager*> props_;

    std::ofstream csv_;
    std::string csvPath_;

    sf::Scalar simulationTime_{0.0};
    sf::Scalar collectiveSetpoint_{0.0};
    sf::Scalar lastCsvZ_{-1.0};
    sf::Scalar lastThrustSumAbs_{0.0};
    sf::Scalar lastThrustZ_{0.0};
    sf::Scalar lastAz_{0.0};
    sf::Vector3 lastLinearVelocity_{0.0, 0.0, 0.0};
    sf::Vector3 lastAngularVelocity_{0.0, 0.0, 0.0};
    bool finished_{false};
    bool firstLogSample_{true};
    int stepCounter_{0};

    static constexpr sf::Scalar PROPELLER_DIAMETER = 0.1;
};

#endif
