/*
    Teleh4zZAxisCrossDomainReverseTestManager.h
    Teleh4z Z-axis cross-domain REVERSE test.

    与原版 Teleh4zZAxisCrossDomainTest 相反：
    机器人从空中悬停出发，向下跨域进入水中，最终在水中保持深度悬停。

    The mission/control logic intentionally follows FluidDynamicsTest:
    fixed Z targets, water/air PID sets, and one scripted cross-domain descent.
*/

#ifndef __Teleh4zZAxisCrossDomainReverseTestManager__
#define __Teleh4zZAxisCrossDomainReverseTestManager__

#include <core/SimulationManager.h>
#include <core/FeatherstoneRobot.h>
#include <entities/solids/Compound.h>
#include <actuators/HybridPropellerManager.h>
#include <sensors/scalar/IMU.h>

#include <array>
#include <string>
#include <vector>

struct PIDCtrl {
    sf::Scalar kp, ki, kd;
    sf::Scalar integ = 0;
    sf::Scalar prev = 0;
    bool first = true;

    PIDCtrl(sf::Scalar p = 0, sf::Scalar i = 0, sf::Scalar d = 0)
        : kp(p), ki(i), kd(d) {}

    sf::Scalar step(sf::Scalar e, sf::Scalar dt) {
        integ += e * dt;
        sf::Scalar der = 0;
        if (!first && dt > 0) {
            der = (e - prev) / dt;
        }
        first = false;
        prev = e;
        return kp * e + ki * integ + kd * der;
    }

    void reset() {
        integ = 0;
        prev = 0;
        first = true;
    }
};

enum class ZAxisMissionState {
    AIR_HOVER = 0,   // 空中悬停（初始阶段）
    DESCEND = 1,     // 向下跨域（空中→水中）
    WATER_HOLD = 2   // 水中深度保持（最终阶段）
};

class Teleh4zZAxisCrossDomainReverseTestManager : public sf::SimulationManager
{
public:
    explicit Teleh4zZAxisCrossDomainReverseTestManager(sf::Scalar stepsPerSecond);
    ~Teleh4zZAxisCrossDomainReverseTestManager() override = default;

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    sf::Transform getRobotPose() const;
    sf::Vector3 getRobotEuler() const;
    sf::Vector3 getRobotLinearVelocity() const;
    sf::Scalar getTargetX() const { return targetX_; }
    sf::Scalar getTargetY() const { return targetY_; }
    sf::Scalar getTargetZ() const { return targetAlt_; }
    sf::Scalar getSimulationTime() const { return simulationTime_; }
    sf::Scalar getLastThrottle() const { return lastThrottle_; }
    const char* getMissionStateName() const;

private:
    void setAirPIDParams();
    void setWaterPIDParams();
    void applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd);
    void applyDebugSingleProp();
    void logDebugSingleProp(const sf::Vector3& pos, const sf::Vector3& euler) const;
    void updateMission(sf::Scalar dt);
    void resetAllPID();

    static sf::Scalar clampScalar(sf::Scalar v, sf::Scalar lo, sf::Scalar hi);
    static sf::Scalar wrapPi(sf::Scalar angle);
    sf::Vector3 quatToEuler(const sf::Quaternion& q) const;
    sf::Vector3 modelEulerToRobotEuler(const sf::Vector3& modelEuler) const;

    sf::Compound* baseLink_;
    sf::FeatherstoneRobot* robot_;
    sf::IMU* imu_;
    std::vector<sf::HybridPropellerManager*> props_;

    PIDCtrl pidPosX_;
    PIDCtrl pidPosY_;
    PIDCtrl pidAlt_;
    PIDCtrl pidRoll_;
    PIDCtrl pidPitch_;
    PIDCtrl pidYawRate_;

    sf::Scalar targetX_;
    sf::Scalar targetY_;
    sf::Scalar targetAlt_;
    sf::Scalar targetRoll_;
    sf::Scalar targetPitch_;
    sf::Scalar targetYawRate_;

    sf::Scalar minSp_;
    sf::Scalar maxSp_;
    sf::Scalar maxSetpointAir_;
    sf::Scalar maxSetpointWater_;
    sf::Scalar waterThrottleLimit_;

    sf::Scalar zWater_;
    sf::Scalar zAir_;
    sf::Scalar airHoverDuration_;
    sf::Scalar waterHoldDuration_;
    sf::Scalar missionTimer_;
    ZAxisMissionState missionState_;
    bool lastInWater_;
    bool firstModeUpdate_;
    bool isKilled_;
    bool autoTestEnabled_;
    bool debugSinglePropEnabled_;

    int stepCounter_;
    int debugPropIndex_;
    sf::Scalar simulationTime_;
    sf::Scalar autoTestDuration_;
    sf::Scalar lastThrottle_;
    sf::Scalar debugPropSetpoint_;
    sf::Vector3 lastLinearVelocity_;

    static constexpr sf::Scalar PROPELLER_DIAMETER = 0.1;
};

#endif
