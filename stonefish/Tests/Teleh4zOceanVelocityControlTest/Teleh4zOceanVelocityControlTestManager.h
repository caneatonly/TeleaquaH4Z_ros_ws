/*
    Teleh4zOceanVelocityControlTestManager.h
    Simple ground test manager for Teleh4z robot.

    This demo creates a flat ground without ocean,
    and places the robot directly on the ground.
*/

#ifndef __Teleh4zOceanVelocityControlTestManager__
#define __Teleh4zOceanVelocityControlTestManager__

#include <core/SimulationManager.h>
#include <core/FeatherstoneRobot.h>
#include <entities/solids/Compound.h>
#include <actuators/HybridPropellerManager.h>
#include <actuators/Thruster.h>
#include <actuators/Servo.h>
#include <sensors/scalar/IMU.h>
#include <fstream>
#include <string>
#include <array>
#include <algorithm>

// PID 控制器结构体
struct PIDCtrl {
    sf::Scalar kp, ki, kd;
    sf::Scalar integ = 0;
    sf::Scalar prev = 0;
    bool first = true;  // 标记是否是第一次调用
    PIDCtrl(sf::Scalar p=0, sf::Scalar i=0, sf::Scalar d=0) : kp(p), ki(i), kd(d) {}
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
    sf::Scalar stepWithDLimit(sf::Scalar e, sf::Scalar dt, sf::Scalar dLimit) {
        integ += e * dt;
        sf::Scalar der = 0;
        if (!first && dt > 0) {
            der = (e - prev) / dt;
        }
        first = false;
        prev = e;
        sf::Scalar dTerm = kd * der;
        if (dLimit >= 0) {
            dTerm = std::max(-dLimit, std::min(dLimit, dTerm));
        }
        return kp * e + ki * integ + dTerm;
    }
    sf::Scalar stepWithDerivative(sf::Scalar e, sf::Scalar derivative, sf::Scalar dt, sf::Scalar dLimit) {
        integ += e * dt;
        first = false;
        prev = e;
        sf::Scalar dTerm = kd * derivative;
        if (dLimit >= 0) {
            dTerm = std::max(-dLimit, std::min(dLimit, dTerm));
        }
        return kp * e + ki * integ + dTerm;
    }
    void reset() { integ = 0; prev = 0; first = true; }
};

enum class FlightControlMode {
    ALT_ONLY = 0,
    ALT_ATTITUDE = 1,
    ALT_ATTITUDE_YAWRATE = 2,
    ALT_ATTITUDE_XY_DAMPING = 3,
    ALT_ATTITUDE_XY_YAW = 4,
    FULL_POSITION = 5
};

enum class VehicleMode {
    FLIGHT = 0,
    MARINE = 1
};

class Teleh4zOceanVelocityControlTestManager : public sf::SimulationManager
{
public:
    Teleh4zOceanVelocityControlTestManager(sf::Scalar stepsPerSecond);
    ~Teleh4zOceanVelocityControlTestManager();

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    // Control methods
    void setPropeller(int index, sf::Scalar setpoint);

    // Kill switch & arm fold control
    void setManualKill(bool killed);
    void toggleManualKill();
    bool isKilled() const;

    bool requestArmFoldToggle();
    bool areArmsFolded() const;
    bool isArmMotionAllowed() const;

    // Flight / marine mode control
    bool requestVehicleMode(VehicleMode mode);
    VehicleMode getVehicleMode() const { return vehicleMode_; }
    const char* getVehicleModeName() const;

    // State queries
    sf::Transform getRobotPose() const;
    sf::Vector3 getRobotEuler() const;
    sf::Vector3 getRobotLinearVelocity() const;

    // PID control methods
    void setTargetPosition(sf::Scalar x, sf::Scalar y, sf::Scalar alt);
    void setTargetYaw(sf::Scalar yaw);
    void setVelocityCommand(sf::Scalar forward, sf::Scalar right, sf::Scalar vertical, sf::Scalar yawRate);
    void setMarineCommand(sf::Scalar forward, sf::Scalar turn);
    void setControlMode(FlightControlMode mode);
    sf::Scalar getTargetX() const { return targetX_; }
    sf::Scalar getTargetY() const { return targetY_; }
    sf::Scalar getTargetAltitude() const { return targetAlt_; }
    sf::Scalar getTargetYaw() const { return targetYaw_; }
    FlightControlMode getControlMode() const { return controlMode_; }
    const char* getControlModeName() const;
    sf::Scalar getMixRollGain() const { return mixRollGain_; }
    sf::Scalar getMixPitchGain() const { return mixPitchGain_; }
    sf::Scalar getMixYawGain() const { return mixYawGain_; }
    sf::Scalar getDesiredAttitudeFilter() const { return desAttitudeFilter_; }
    const char* getAttitudeDSourceName() const { return attitudeGyroD_ ? "GYRO" : "ERROR"; }
    sf::Scalar getCommandForward() const { return cmdForward_; }
    sf::Scalar getCommandRight() const { return cmdRight_; }
    sf::Scalar getCommandVertical() const { return cmdVertical_; }
    sf::Scalar getCommandYawRate() const { return cmdYawRate_; }
    sf::Scalar getMarineLeftSetpoint() const { return marineLeftSetpoint_; }
    sf::Scalar getMarineRightSetpoint() const { return marineRightSetpoint_; }

private:
    // PID control helpers
    void setAirPIDParams();
    void applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd);
    void applyMarineCommand();
    void stopMarineThrusters();
    bool isMarineModeAllowed(std::string* reason = nullptr);
    static sf::Scalar clampScalar(sf::Scalar v, sf::Scalar lo, sf::Scalar hi);
    static sf::Scalar wrapPi(sf::Scalar angle);
    sf::Scalar slewTarget(sf::Scalar current, sf::Scalar target, sf::Scalar rate, sf::Scalar dt) const;
    void stabilizeKilledRobotOnGround(const sf::Vector3& pos);

    // PID controllers
    PIDCtrl pidPosX_;
    PIDCtrl pidPosY_;
    PIDCtrl pidAlt_;
    PIDCtrl pidRoll_;
    PIDCtrl pidPitch_;
    PIDCtrl pidYaw_;
    PIDCtrl pidYawRate_;

    // Target state
    sf::Scalar targetX_;
    sf::Scalar targetY_;
    sf::Scalar targetAlt_;
    sf::Scalar targetYaw_;
    sf::Scalar controlTargetX_;
    sf::Scalar controlTargetY_;
    sf::Scalar controlTargetAlt_;
    sf::Scalar controlTargetYaw_;
    sf::Scalar targetRoll_;
    sf::Scalar targetPitch_;
    sf::Scalar targetYawRate_;
    bool yawTargetInitialized_;
    sf::Scalar cmdForward_;
    sf::Scalar cmdRight_;
    sf::Scalar cmdVertical_;
    sf::Scalar cmdYawRate_;
    VehicleMode vehicleMode_;
    sf::Scalar marineForward_;
    sf::Scalar marineTurn_;
    sf::Scalar marineLeftSetpoint_;
    sf::Scalar marineRightSetpoint_;

    // Control parameters
    FlightControlMode controlMode_;
    sf::Scalar maxSp_;
    sf::Scalar minSp_;
    sf::Scalar hoverSetpoint_;
    sf::Scalar verticalDamping_;
    sf::Scalar verticalDampingBand_;
    sf::Scalar altitudeTargetRate_;
    sf::Scalar xyTargetRate_;
    sf::Scalar yawTargetRateLimit_;
    sf::Scalar xyVelDampingX_;
    sf::Scalar xyVelDampingY_;
    sf::Scalar xyPosAssistX_;
    sf::Scalar xyPosAssistY_;
    bool xyYawCompensation_;
    sf::Scalar velocityKpX_;
    sf::Scalar velocityKpY_;
    sf::Scalar maxTilt_;
    sf::Scalar maxAttitudeCmd_;
    sf::Scalar attitudeDeadband_;
    sf::Scalar attitudeOutputFilter_;
    sf::Scalar desAttitudeFilter_;
    sf::Scalar attitudeRollDLimit_;
    sf::Scalar attitudePitchDLimit_;
    bool attitudeGyroD_;
    sf::Scalar mixRollGain_;
    sf::Scalar mixPitchGain_;
    sf::Scalar mixYawGain_;
    sf::Scalar maxYawRate_;
    sf::Scalar maxYawCmd_;
    sf::Scalar yawTiltGuardStart_;
    sf::Scalar yawTiltGuardEnd_;
    sf::Scalar lastThrottle_;
    sf::Scalar lastRollOut_;
    sf::Scalar lastPitchOut_;
    sf::Scalar lastYawOut_;
    sf::Scalar lastDesRoll_;
    sf::Scalar lastDesPitch_;
    std::array<sf::Scalar, 4> lastPropSetpoints_;

    // Kill switch state
    bool manualKilled_;
    bool tiltKilled_;

    // Arm fold state
    bool armsFolded_;
    bool armFoldTargetFolded_;
    sf::Servo* armLeftServo_;
    sf::Servo* armRightServo_;
    sf::Scalar motorEnableRequestTime_;

    static constexpr sf::Scalar ARM_FOLDED_ANGLE = 0.05;
    static constexpr sf::Scalar ARM_DEPLOYED_ANGLE = M_PI_2;
    static constexpr sf::Scalar GROUND_PARKING_POSE_Z = -0.03;

    // Delayed startup parameters
    sf::Scalar startupDelay_;  // Startup delay (seconds)
    bool motorEnabled_;        // Whether motors are enabled

    // Robot components
    sf::Compound* baseLink_;
    sf::FeatherstoneRobot* robot_;

    // Hybrid propellers (4 units)
    std::vector<sf::HybridPropellerManager*> props_;

    // Rear-bottom underwater thrusters (2 units)
    sf::Thruster* rearBottomThrusterLeft_;
    sf::Thruster* rearBottomThrusterRight_;

    // Propeller parameters
    static constexpr sf::Scalar PROPELLER_DIAMETER = 0.1;
    static constexpr sf::Scalar MAX_SETPOINT_AIR = 10000.0;
    static constexpr sf::Scalar MAX_SETPOINT_WATER = 100.0;
    static constexpr sf::Scalar MAX_CONTROL_SETPOINT = 30.0;
    static constexpr sf::Scalar HOVER_CONTROL_SETPOINT = 9.0;

    // Sensors
    sf::IMU* imu_;

    // State
    int stepCounter_;
    sf::Scalar simulationTime_;
    bool autoTestEnabled_;
    sf::Scalar autoTestDuration_;
    bool altitudeLogEnabled_;
    std::string altitudeLogPath_;
    std::ofstream altitudeLog_;
    bool hydroLogEnabled_;
    std::string hydroLogPath_;
    std::ofstream hydroLog_;
    int hydroLogStride_;
    bool targetStepEnabled_;
    bool targetStepApplied_;
    sf::Scalar targetStepTime_;
    sf::Scalar targetStepHeight_;
    bool targetXYStepEnabled_;
    bool targetXYStepApplied_;
    sf::Scalar targetXYStepTime_;
    sf::Scalar targetXYStepX_;
    sf::Scalar targetXYStepY_;
    bool targetYawStepEnabled_;
    bool targetYawStepApplied_;
    sf::Scalar targetYawStepTime_;
    sf::Scalar targetYawStep_;

    // Helper methods
    sf::Vector3 quatToEuler(const sf::Quaternion& q) const;
    sf::Vector3 modelEulerToRobotEuler(const sf::Vector3& modelEuler) const;
    void logFlightSample(const sf::Vector3& targetPos, const sf::Vector3& pos,
                         const sf::Vector3& linearVel, const sf::Vector3& angularVel,
                         const sf::Vector3& euler, sf::Scalar altErr, sf::Scalar altOut,
                         sf::Scalar throttle, sf::Scalar rollOut, sf::Scalar pitchOut,
                         sf::Scalar yawOut, sf::Scalar tiltAngle,
                         sf::Scalar saturationRatio,
                         sf::Scalar desRoll, sf::Scalar desPitch);
    void logHydroSample(sf::SolidEntity* body, const sf::Vector3& pos,
                        const sf::Vector3& linearVel, const sf::Vector3& angularVel,
                        const sf::Vector3& euler, sf::Scalar dt,
                        sf::Scalar throttle);
};

#endif
