/*
    Teleh4zOceanVelocityControlTestManager.cpp
    Simple ground test manager implementation for Teleh4z robot.
*/

#include "Teleh4zOceanVelocityControlTestManager.h"

#include <entities/solids/Polyhedron.h>
#include <entities/solids/Compound.h>
#include <entities/FeatherstoneEntity.h>
#include <core/FeatherstoneRobot.h>
#include <core/NED.h>
#include <utils/SystemUtil.hpp>
#include <actuators/ActuatorDynamics.h>
#include <entities/statics/Plane.h>
#include <core/SimulationApp.h>
#include <iostream>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <entities/statics/Obstacle.h>

namespace
{
constexpr sf::Scalar kMinMarineSetpoint = -1.0;
constexpr sf::Scalar kMaxMarineSetpoint = 1.0;
constexpr sf::Scalar kRearBottomThrusterX = -0.115;
constexpr sf::Scalar kRearBottomThrusterY = 0.025;
constexpr sf::Scalar kRearBottomThrusterZ = -0.0325;
constexpr sf::Scalar kWaterThrusterTau = 0.01875;
constexpr sf::Scalar kWaterThrustCoefficient = 1.224e-6;
constexpr sf::Scalar kMarineMinSubmergedVolume = 1e-7;
}

Teleh4zOceanVelocityControlTestManager::Teleh4zOceanVelocityControlTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE)
    , baseLink_(nullptr)
    , robot_(nullptr)
    , imu_(nullptr)
    , stepCounter_(0)
    , targetX_(0.0)
    , targetY_(0.0)
    , targetAlt_(-0.5)  // 目标高度 0.5m (z < 0 表示在地面之上)
    , targetYaw_(0.0)
    , controlTargetX_(targetX_)
    , controlTargetY_(targetY_)
    , controlTargetAlt_(targetAlt_)
    , controlTargetYaw_(targetYaw_)
    , targetRoll_(0.0)
    , targetPitch_(0.0)
    , targetYawRate_(0.0)
    , yawTargetInitialized_(false)
    , cmdForward_(0.0)
    , cmdRight_(0.0)
    , cmdVertical_(0.0)
    , cmdYawRate_(0.0)
    , vehicleMode_(VehicleMode::FLIGHT)
    , marineForward_(0.0)
    , marineTurn_(0.0)
    , marineLeftSetpoint_(0.0)
    , marineRightSetpoint_(0.0)
    , controlMode_(FlightControlMode::FULL_POSITION)
    , maxSp_(MAX_CONTROL_SETPOINT)
    , minSp_(0.0)
    , hoverSetpoint_(HOVER_CONTROL_SETPOINT)
    , verticalDamping_(14.0)
    , verticalDampingBand_(0.30)
    , altitudeTargetRate_(1.2)
    , xyTargetRate_(0.50)
    , yawTargetRateLimit_(0.35)
    , xyVelDampingX_(0.18)
    , xyVelDampingY_(0.18)
    , xyPosAssistX_(0.04)
    , xyPosAssistY_(0.04)
    , xyYawCompensation_(true)
    , velocityKpX_(0.55)
    , velocityKpY_(0.55)
    , maxTilt_(sf::Scalar(8.0 * M_PI / 180.0))
    , maxAttitudeCmd_(0.15)
    , attitudeDeadband_(sf::Scalar(0.10 * M_PI / 180.0))
    , attitudeOutputFilter_(0.0)
    , desAttitudeFilter_(0.0)
    , attitudeRollDLimit_(-1.0)
    , attitudePitchDLimit_(-1.0)
    , attitudeGyroD_(true)
    , mixRollGain_(10.0)
    , mixPitchGain_(10.0)
    , mixYawGain_(20.0)
    , maxYawRate_(0.35)
    , maxYawCmd_(0.03)
    , yawTiltGuardStart_(sf::Scalar(0.0))
    , yawTiltGuardEnd_(sf::Scalar(0.0))
    , lastThrottle_(0.0)
    , lastRollOut_(0.0)
    , lastPitchOut_(0.0)
    , lastYawOut_(0.0)
    , lastDesRoll_(0.0)
    , lastDesPitch_(0.0)
    , lastPropSetpoints_{0.0, 0.0, 0.0, 0.0}
    , manualKilled_(false)
    , tiltKilled_(false)
    , armsFolded_(true)
    , armFoldTargetFolded_(true)
    , armLeftServo_(nullptr)
    , armRightServo_(nullptr)
    , motorEnableRequestTime_(0.0)
    , startupDelay_(3.0)  // 延时 3 秒启动
    , motorEnabled_(false)
    , rearBottomThrusterLeft_(nullptr)
    , rearBottomThrusterRight_(nullptr)
    , simulationTime_(0.0)
    , autoTestEnabled_(false)
    , autoTestDuration_(0.0)
    , altitudeLogEnabled_(false)
    , altitudeLogPath_("teleh4z_altitude_response.csv")
    , hydroLogEnabled_(false)
    , hydroLogPath_("teleh4z_hydro_debug.csv")
    , hydroLogStride_(1)
    , targetStepEnabled_(false)
    , targetStepApplied_(false)
    , targetStepTime_(0.0)
    , targetStepHeight_(0.0)
    , targetXYStepEnabled_(false)
    , targetXYStepApplied_(false)
    , targetXYStepTime_(0.0)
    , targetXYStepX_(0.0)
    , targetXYStepY_(0.0)
    , targetYawStepEnabled_(false)
    , targetYawStepApplied_(false)
    , targetYawStepTime_(0.0)
    , targetYawStep_(0.0)
{
    // 初始化 PID 参数
    setAirPIDParams();

    if (const char* env = std::getenv("SF_HOVER_SETPOINT")) {
        hoverSetpoint_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_VERTICAL_DAMPING")) {
        verticalDamping_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_VERTICAL_DAMPING_BAND")) {
        verticalDampingBand_ = std::max(sf::Scalar(0.01), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_ALTITUDE_TARGET_RATE")) {
        altitudeTargetRate_ = std::max(sf::Scalar(0.05), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_XY_TARGET_RATE")) {
        xyTargetRate_ = std::max(sf::Scalar(0.05), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_YAW_TARGET_RATE")) {
        yawTargetRateLimit_ = std::max(sf::Scalar(0.05), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_XY_VEL_DAMPING_X")) {
        xyVelDampingX_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_XY_VEL_DAMPING_Y")) {
        xyVelDampingY_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_XY_POS_ASSIST_X")) {
        xyPosAssistX_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_XY_POS_ASSIST_Y")) {
        xyPosAssistY_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_XY_YAW_COMPENSATION")) {
        xyYawCompensation_ = std::stod(env) != 0.0;
    }
    if (const char* env = std::getenv("SF_VEL_X_KP")) {
        velocityKpX_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_VEL_Y_KP")) {
        velocityKpY_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_TILT_DEG")) {
        maxTilt_ = sf::Scalar(std::stod(env) * M_PI / 180.0);
    }
    if (const char* env = std::getenv("SF_MAX_ATTITUDE_CMD")) {
        maxAttitudeCmd_ = std::max(sf::Scalar(0.05), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_ATTITUDE_DEADBAND_DEG")) {
        attitudeDeadband_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env) * M_PI / 180.0));
    }
    if (const char* env = std::getenv("SF_ATTITUDE_OUTPUT_FILTER")) {
        attitudeOutputFilter_ = clampScalar(sf::Scalar(std::stod(env)), sf::Scalar(0.0), sf::Scalar(1.0));
    }
    if (const char* env = std::getenv("SF_DES_ATTITUDE_FILTER")) {
        desAttitudeFilter_ = clampScalar(sf::Scalar(std::stod(env)), sf::Scalar(0.0), sf::Scalar(0.95));
    }
    if (const char* env = std::getenv("SF_ATTITUDE_D_LIMIT")) {
        attitudeRollDLimit_ = std::stod(env);
        attitudePitchDLimit_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ROLL_D_LIMIT")) {
        attitudeRollDLimit_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_PITCH_D_LIMIT")) {
        attitudePitchDLimit_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ATTITUDE_D_SOURCE")) {
        std::string source(env);
        attitudeGyroD_ = (source == "GYRO" || source == "gyro" || source == "1");
    }
    if (const char* env = std::getenv("SF_MIX_ROLL_GAIN")) {
        mixRollGain_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MIX_PITCH_GAIN")) {
        mixPitchGain_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MIX_YAW_GAIN")) {
        mixYawGain_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_YAW_RATE")) {
        maxYawRate_ = std::max(sf::Scalar(0.05), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_YAW_CMD")) {
        maxYawCmd_ = std::max(sf::Scalar(0.01), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_YAW_TILT_GUARD_START_DEG")) {
        yawTiltGuardStart_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env) * M_PI / 180.0));
    }
    if (const char* env = std::getenv("SF_YAW_TILT_GUARD_END_DEG")) {
        yawTiltGuardEnd_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env) * M_PI / 180.0));
    }
    if (const char* env = std::getenv("SF_CONTROL_MODE")) {
        std::string mode(env);
        if (mode == "ALT_ONLY" || mode == "0") controlMode_ = FlightControlMode::ALT_ONLY;
        else if (mode == "ALT_ATTITUDE" || mode == "1") controlMode_ = FlightControlMode::ALT_ATTITUDE;
        else if (mode == "ALT_ATTITUDE_YAWRATE" || mode == "2") controlMode_ = FlightControlMode::ALT_ATTITUDE_YAWRATE;
        else if (mode == "ALT_ATTITUDE_XY_DAMPING" || mode == "3") controlMode_ = FlightControlMode::ALT_ATTITUDE_XY_DAMPING;
        else if (mode == "ALT_ATTITUDE_XY_YAW" || mode == "4") controlMode_ = FlightControlMode::ALT_ATTITUDE_XY_YAW;
        else if (mode == "FULL_POSITION" || mode == "5") controlMode_ = FlightControlMode::FULL_POSITION;
    }
    if (const char* env = std::getenv("SF_AUTOTEST_DURATION")) {
        autoTestDuration_ = std::stod(env);
        autoTestEnabled_ = autoTestDuration_ > 0.0;
    }
    if (const char* env = std::getenv("SF_TARGET_STEP_TIME")) {
        targetStepTime_ = std::stod(env);
        targetStepEnabled_ = targetStepTime_ > 0.0;
    }
    if (const char* env = std::getenv("SF_TARGET_STEP_HEIGHT")) {
        targetStepHeight_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_TARGET_XY_STEP_TIME")) {
        targetXYStepTime_ = std::stod(env);
        targetXYStepEnabled_ = targetXYStepTime_ > 0.0;
    }
    if (const char* env = std::getenv("SF_TARGET_STEP_X")) {
        targetXYStepX_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_TARGET_STEP_Y")) {
        targetXYStepY_ = std::stod(env);
    }
    if (const char* env = std::getenv("SF_TARGET_YAW_STEP_TIME")) {
        targetYawStepTime_ = std::stod(env);
        targetYawStepEnabled_ = targetYawStepTime_ > 0.0;
    }
    if (const char* env = std::getenv("SF_TARGET_STEP_YAW_DEG")) {
        targetYawStep_ = sf::Scalar(std::stod(env) * M_PI / 180.0);
    }
    if (const char* env = std::getenv("SF_ALTITUDE_LOG")) {
        altitudeLogEnabled_ = std::string(env) != "0";
    }
    if (const char* env = std::getenv("SF_ALTITUDE_LOG_PATH")) {
        altitudeLogPath_ = env;
    }
    if (const char* env = std::getenv("SF_HYDRO_LOG")) {
        hydroLogEnabled_ = std::string(env) != "0";
    }
    if (const char* env = std::getenv("SF_HYDRO_LOG_PATH")) {
        hydroLogPath_ = env;
    }
    if (const char* env = std::getenv("SF_HYDRO_LOG_STRIDE")) {
        hydroLogStride_ = std::max(1, std::stoi(env));
    }
}

Teleh4zOceanVelocityControlTestManager::~Teleh4zOceanVelocityControlTestManager()
{
    if (altitudeLog_.is_open()) {
        altitudeLog_.close();
    }
    if (hydroLog_.is_open()) {
        hydroLog_.close();
    }
}

sf::Scalar Teleh4zOceanVelocityControlTestManager::clampScalar(sf::Scalar v, sf::Scalar lo, sf::Scalar hi)
{
    return std::max(lo, std::min(hi, v));
}

sf::Scalar Teleh4zOceanVelocityControlTestManager::wrapPi(sf::Scalar angle)
{
    while (angle > M_PI) angle -= sf::Scalar(2.0 * M_PI);
    while (angle < -M_PI) angle += sf::Scalar(2.0 * M_PI);
    return angle;
}

sf::Scalar Teleh4zOceanVelocityControlTestManager::slewTarget(
    sf::Scalar current,
    sf::Scalar target,
    sf::Scalar rate,
    sf::Scalar dt) const
{
    sf::Scalar delta = target - current;
    sf::Scalar maxDelta = std::max(sf::Scalar(0.0), rate) * dt;
    if (std::abs(delta) <= maxDelta) {
        return target;
    }
    return current + (delta > sf::Scalar(0.0) ? maxDelta : -maxDelta);
}

void Teleh4zOceanVelocityControlTestManager::stabilizeKilledRobotOnGround(const sf::Vector3& pos)
{
    (void)pos;
    // Ocean test: keep killed robots free-floating instead of parking them on a ground plane.
}

sf::Vector3 Teleh4zOceanVelocityControlTestManager::quatToEuler(const sf::Quaternion& q) const
{
    sf::Scalar ysqr = q.y() * q.y();
    sf::Scalar t0 = 2.0 * (q.w() * q.x() + q.y() * q.z());
    sf::Scalar t1 = 1.0 - 2.0 * (q.x() * q.x() + ysqr);
    sf::Scalar roll = std::atan2(t0, t1);

    sf::Scalar t2 = 2.0 * (q.w() * q.y() - q.z() * q.x());
    t2 = std::max(sf::Scalar(-1.0), std::min(sf::Scalar(1.0), t2));
    sf::Scalar pitch = std::asin(t2);

    sf::Scalar t3 = 2.0 * (q.w() * q.z() + q.x() * q.y());
    sf::Scalar t4 = 1.0 - 2.0 * (ysqr + q.z() * q.z());
    sf::Scalar yaw = std::atan2(t3, t4);

    return sf::Vector3(roll, pitch, yaw);
}

sf::Vector3 Teleh4zOceanVelocityControlTestManager::modelEulerToRobotEuler(const sf::Vector3& modelEuler) const
{
    // The imported model is upright at model roll = +/-pi. For control and HUD
    // display, treat that orientation as the robot's physical roll = 0.
    return sf::Vector3(
        wrapPi(modelEuler.x() - sf::Scalar(M_PI)),
        modelEuler.y(),
        modelEuler.z()
    );
}

void Teleh4zOceanVelocityControlTestManager::setAirPIDParams()
{
    // Ground-test gains are intentionally gentle because setpoint 100 maps to
    // full air-propeller command in HybridPropellerManager.
    pidPosX_ = PIDCtrl(0.16, 0.0, 0.0);
    pidPosY_ = PIDCtrl(0.16, 0.0, 0.0);
    pidAlt_ = PIDCtrl(45.0, 0.0, 15.0);
    pidRoll_ = PIDCtrl(6.0, 0.0, 3.0);
    pidPitch_ = PIDCtrl(6.0, 0.0, 3.0);
    pidYaw_ = PIDCtrl(0.55, 0.0, 0.0);
    pidYawRate_ = PIDCtrl(1.1, 0.0, 0.12);

    if (const char* env = std::getenv("SF_ALT_KP")) {
        pidAlt_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ALT_KI")) {
        pidAlt_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ALT_KD")) {
        pidAlt_.kd = std::stod(env);
    }
    if (const char* env = std::getenv("SF_POS_X_KP")) {
        pidPosX_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_POS_X_KI")) {
        pidPosX_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_POS_X_KD")) {
        pidPosX_.kd = std::stod(env);
    }
    if (const char* env = std::getenv("SF_POS_Y_KP")) {
        pidPosY_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_POS_Y_KI")) {
        pidPosY_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_POS_Y_KD")) {
        pidPosY_.kd = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ROLL_KP")) {
        pidRoll_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ROLL_KI")) {
        pidRoll_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_ROLL_KD")) {
        pidRoll_.kd = std::stod(env);
    }
    if (const char* env = std::getenv("SF_PITCH_KP")) {
        pidPitch_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_PITCH_KI")) {
        pidPitch_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_PITCH_KD")) {
        pidPitch_.kd = std::stod(env);
    }
    if (const char* env = std::getenv("SF_YAW_KP")) {
        pidYaw_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_YAW_KI")) {
        pidYaw_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_YAW_KD")) {
        pidYaw_.kd = std::stod(env);
    }
    if (const char* env = std::getenv("SF_YAW_RATE_KP")) {
        pidYawRate_.kp = std::stod(env);
    }
    if (const char* env = std::getenv("SF_YAW_RATE_KI")) {
        pidYawRate_.ki = std::stod(env);
    }
    if (const char* env = std::getenv("SF_YAW_RATE_KD")) {
        pidYawRate_.kd = std::stod(env);
    }
}

void Teleh4zOceanVelocityControlTestManager::applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd)
{
    // X型四旋翼混控
    // Prop[0] = 左前, Prop[1] = 左后
    // Prop[2] = 右前, Prop[3] = 右后
    //
    // All propellers use the same setpoint sign for collective throttle.

    // Symmetric mixer:
    // positive rollCmd  -> more left thrust, less right thrust
    // positive pitchCmd -> more rear thrust, less front thrust
    sf::Scalar thrust0 = th + mixRollGain_ * rollCmd - mixPitchGain_ * pitchCmd - mixYawGain_ * yawCmd;  // 左前
    sf::Scalar thrust1 = th + mixRollGain_ * rollCmd + mixPitchGain_ * pitchCmd + mixYawGain_ * yawCmd;  // 左后
    sf::Scalar thrust2 = th - mixRollGain_ * rollCmd - mixPitchGain_ * pitchCmd + mixYawGain_ * yawCmd;  // 右前
    sf::Scalar thrust3 = th - mixRollGain_ * rollCmd + mixPitchGain_ * pitchCmd - mixYawGain_ * yawCmd;  // 右后

    // 限幅
    auto clamp = [this](sf::Scalar v) {
        return clampScalar(v, minSp_, maxSp_);
    };

    lastPropSetpoints_[0] = clamp(thrust0);
    lastPropSetpoints_[1] = clamp(thrust1);
    lastPropSetpoints_[2] = clamp(thrust2);
    lastPropSetpoints_[3] = clamp(thrust3);

    // 应用到推进器 - 所有推进器使用相同的符号
    if (props_[0]) props_[0]->setSetpoint(lastPropSetpoints_[0]);
    if (props_[1]) props_[1]->setSetpoint(lastPropSetpoints_[1]);
    if (props_[2]) props_[2]->setSetpoint(lastPropSetpoints_[2]);
    if (props_[3]) props_[3]->setSetpoint(lastPropSetpoints_[3]);
}

void Teleh4zOceanVelocityControlTestManager::setTargetPosition(sf::Scalar x, sf::Scalar y, sf::Scalar alt)
{
    targetX_ = x;
    targetY_ = y;
    targetAlt_ = alt;
}

void Teleh4zOceanVelocityControlTestManager::setTargetYaw(sf::Scalar yaw)
{
    targetYaw_ = wrapPi(yaw);
    yawTargetInitialized_ = true;
}

void Teleh4zOceanVelocityControlTestManager::setVelocityCommand(
    sf::Scalar forward,
    sf::Scalar right,
    sf::Scalar vertical,
    sf::Scalar yawRate)
{
    cmdForward_ = forward;
    cmdRight_ = right;
    cmdVertical_ = vertical;
    cmdYawRate_ = yawRate;
}

void Teleh4zOceanVelocityControlTestManager::setMarineCommand(sf::Scalar forward, sf::Scalar turn)
{
    marineForward_ = clampScalar(forward, kMinMarineSetpoint, kMaxMarineSetpoint);
    marineTurn_ = clampScalar(turn, kMinMarineSetpoint, kMaxMarineSetpoint);
}

void Teleh4zOceanVelocityControlTestManager::applyMarineCommand()
{
    marineLeftSetpoint_ = clampScalar(
        marineForward_ + marineTurn_,
        kMinMarineSetpoint,
        kMaxMarineSetpoint);
    marineRightSetpoint_ = clampScalar(
        marineForward_ - marineTurn_,
        kMinMarineSetpoint,
        kMaxMarineSetpoint);

    if (rearBottomThrusterLeft_) {
        rearBottomThrusterLeft_->setSetpoint(marineLeftSetpoint_);
    }
    if (rearBottomThrusterRight_) {
        rearBottomThrusterRight_->setSetpoint(marineRightSetpoint_);
    }
}

void Teleh4zOceanVelocityControlTestManager::stopMarineThrusters()
{
    marineForward_ = 0.0;
    marineTurn_ = 0.0;
    marineLeftSetpoint_ = 0.0;
    marineRightSetpoint_ = 0.0;
    if (rearBottomThrusterLeft_) {
        rearBottomThrusterLeft_->setSetpoint(0.0);
    }
    if (rearBottomThrusterRight_) {
        rearBottomThrusterRight_->setSetpoint(0.0);
    }
}

void Teleh4zOceanVelocityControlTestManager::setControlMode(FlightControlMode mode)
{
    controlMode_ = mode;
    pidPosX_.reset();
    pidPosY_.reset();
    pidRoll_.reset();
    pidPitch_.reset();
    pidYaw_.reset();
    pidYawRate_.reset();
    lastRollOut_ = 0.0;
    lastPitchOut_ = 0.0;
    lastYawOut_ = 0.0;
    lastDesRoll_ = 0.0;
    lastDesPitch_ = 0.0;
}

// ====== Kill Switch & Arm Fold ======

bool Teleh4zOceanVelocityControlTestManager::isKilled() const
{
    return manualKilled_ || tiltKilled_;
}

bool Teleh4zOceanVelocityControlTestManager::isMarineModeAllowed(std::string* reason)
{
    if (!isKilled() || motorEnabled_) {
        if (reason) *reason = "motors must be killed first";
        return false;
    }
    if (!armsFolded_) {
        if (reason) *reason = "arms are deployed";
        return false;
    }
    if (!getOcean()) {
        if (reason) *reason = "ocean is not available";
        return false;
    }

    bool touchesWater = false;
    sf::Scalar referenceDepth = 0.0;
    if (baseLink_) {
        touchesWater = baseLink_->getSubmergedVolume() > kMarineMinSubmergedVolume
            || baseLink_->getWettedSurface() > sf::Scalar(0.0);

        sf::Vector3 aabbMin;
        sf::Vector3 aabbMax;
        baseLink_->getAABB(aabbMin, aabbMax);
        sf::Vector3 d = aabbMax - aabbMin;
        const sf::Vector3 corners[] = {
            aabbMin,
            aabbMax,
            aabbMin + sf::Vector3(d.x(), 0, 0),
            aabbMin + sf::Vector3(0, d.y(), 0),
            aabbMin + sf::Vector3(d.x(), d.y(), 0),
            aabbMin + sf::Vector3(0, 0, d.z()),
            aabbMin + sf::Vector3(d.x(), 0, d.z()),
            aabbMin + sf::Vector3(0, d.y(), d.z())
        };
        for (const sf::Vector3& corner : corners) {
            if (getOcean()->GetDepth(corner) >= sf::Scalar(0.0)) {
                touchesWater = true;
                break;
            }
        }

        referenceDepth = getOcean()->GetDepth(baseLink_->getCGTransform().getOrigin());
    } else {
        referenceDepth = getOcean()->GetDepth(getRobotPose().getOrigin());
        touchesWater = referenceDepth >= sf::Scalar(0.0);
    }

    if (!touchesWater) {
        if (reason) {
            *reason = "robot is not safely in water"
                " depth=" + std::to_string(static_cast<double>(referenceDepth))
                + " submerged_volume=" + std::to_string(static_cast<double>(baseLink_ ? baseLink_->getSubmergedVolume() : 0.0))
                + " wetted_surface=" + std::to_string(static_cast<double>(baseLink_ ? baseLink_->getWettedSurface() : 0.0));
        }
        return false;
    }

    return true;
}

bool Teleh4zOceanVelocityControlTestManager::requestVehicleMode(VehicleMode mode)
{
    if (vehicleMode_ == mode) {
        return true;
    }

    if (mode == VehicleMode::MARINE) {
        std::string reason;
        if (!isMarineModeAllowed(&reason)) {
            std::cout << "[MODE] Marine mode rejected: " << reason << std::endl;
            return false;
        }

        applyMix(0, 0, 0, 0);
        for (auto* prop : props_) {
            if (prop) {
                prop->ForceStop();
            }
        }
        setVelocityCommand(0, 0, 0, 0);
        vehicleMode_ = VehicleMode::MARINE;
        std::cout << "[MODE] Switched to MARINE mode" << std::endl;
        return true;
    }

    stopMarineThrusters();
    setVelocityCommand(0, 0, 0, 0);
    vehicleMode_ = VehicleMode::FLIGHT;
    std::cout << "[MODE] Switched to FLIGHT mode; marine thrusters stopped" << std::endl;
    return true;
}

const char* Teleh4zOceanVelocityControlTestManager::getVehicleModeName() const
{
    switch (vehicleMode_) {
        case VehicleMode::FLIGHT: return "FLIGHT";
        case VehicleMode::MARINE: return "MARINE";
    }
    return "UNKNOWN";
}

void Teleh4zOceanVelocityControlTestManager::toggleManualKill()
{
    setManualKill(!manualKilled_);
}

void Teleh4zOceanVelocityControlTestManager::setManualKill(bool killed)
{
    if (manualKilled_ == killed) return;

    if (!killed && armsFolded_) {
        std::cout << "[CTRL] Cannot arm: arms are folded" << std::endl;
        return;
    }

    manualKilled_ = killed;
    if (manualKilled_) {
        applyMix(0, 0, 0, 0);
        stopMarineThrusters();
        for (auto* prop : props_) {
            if (prop) {
                prop->ForceStop();
            }
        }
        stabilizeKilledRobotOnGround(getRobotPose().getOrigin());
        setVelocityCommand(0, 0, 0, 0);
        motorEnabled_ = false;
        pidAlt_.reset();
        pidPosX_.reset();
        pidPosY_.reset();
        pidRoll_.reset();
        pidPitch_.reset();
        pidYaw_.reset();
        pidYawRate_.reset();
        std::cout << "[CTRL] MANUAL KILL: motors off" << std::endl;
    } else {
        motorEnabled_ = false;
        motorEnableRequestTime_ = simulationTime_;
        std::cout << "[CTRL] MANUAL ARM: startup delay restarted" << std::endl;
    }
}

bool Teleh4zOceanVelocityControlTestManager::isArmMotionAllowed() const
{
    return vehicleMode_ == VehicleMode::FLIGHT && isKilled() && !motorEnabled_;
}

bool Teleh4zOceanVelocityControlTestManager::areArmsFolded() const
{
    return armsFolded_;
}

bool Teleh4zOceanVelocityControlTestManager::requestArmFoldToggle()
{
    if (!isArmMotionAllowed()) {
        std::cout << "[ARM] Fold toggle rejected: flight mode with killed motors is required" << std::endl;
        return false;
    }

    armFoldTargetFolded_ = !armFoldTargetFolded_;
    armsFolded_ = armFoldTargetFolded_;

    const sf::Scalar target = armsFolded_ ? ARM_FOLDED_ANGLE : ARM_DEPLOYED_ANGLE;

    if (armLeftServo_) {
        armLeftServo_->setDesiredPosition(target);
    }
    if (armRightServo_) {
        armRightServo_->setDesiredPosition(target);
    }

    std::cout << "[ARM] Arms " << (armsFolded_ ? "FOLDED" : "DEPLOYED") << std::endl;
    return true;
}

const char* Teleh4zOceanVelocityControlTestManager::getControlModeName() const
{
    switch (controlMode_) {
        case FlightControlMode::ALT_ONLY: return "ALT_ONLY";
        case FlightControlMode::ALT_ATTITUDE: return "ALT_ATTITUDE";
        case FlightControlMode::ALT_ATTITUDE_YAWRATE: return "ALT_ATTITUDE_YAWRATE";
        case FlightControlMode::ALT_ATTITUDE_XY_DAMPING: return "ALT_ATTITUDE_XY_DAMPING";
        case FlightControlMode::ALT_ATTITUDE_XY_YAW: return "ALT_ATTITUDE_XY_YAW";
        case FlightControlMode::FULL_POSITION: return "FULL_POSITION";
    }
    return "UNKNOWN";
}

void Teleh4zOceanVelocityControlTestManager::BuildScenario()
{
    simulationTime_ = 0.0;
    stepCounter_ = 0;
    motorEnabled_ = false;
    manualKilled_ = true;
    tiltKilled_ = false;
    armsFolded_ = true;
    armFoldTargetFolded_ = true;
    vehicleMode_ = VehicleMode::FLIGHT;
    stopMarineThrusters();
    motorEnableRequestTime_ = simulationTime_;
    targetStepApplied_ = false;
    targetXYStepApplied_ = false;
    targetYawStepApplied_ = false;
    controlTargetX_ = 0.0;
    controlTargetY_ = 0.0;
    controlTargetAlt_ = targetAlt_;
    controlTargetYaw_ = targetYaw_;
    lastThrottle_ = 0.0;
    lastRollOut_ = 0.0;
    lastPitchOut_ = 0.0;
    lastYawOut_ = 0.0;
    lastDesRoll_ = 0.0;
    lastDesPitch_ = 0.0;
    lastPropSetpoints_ = {0.0, 0.0, 0.0, 0.0};
    if (altitudeLogEnabled_) {
        altitudeLog_.open(altitudeLogPath_);
        altitudeLog_ << "time,mode,target_x,target_y,target_height,target_yaw,"
                     << "x,y,z,height,vx,vy,vz,wx,wy,wz,"
                     << "roll,pitch,yaw,des_roll,des_pitch,alt_err,alt_out,throttle,roll_out,pitch_out,yaw_out,"
                     << "prop0_sp,prop1_sp,prop2_sp,prop3_sp,tilt_angle,saturation,killed\n";
        altitudeLog_ << std::fixed << std::setprecision(6);
        std::cout << "[FLIGHT_LOG] Writing flight response to " << altitudeLogPath_ << std::endl;
    }
    if (hydroLogEnabled_) {
        hydroLog_.open(hydroLogPath_);
        hydroLog_ << "time,step,dt,killed,motor_enabled,body_fluid_position,"
                  << "x,y,z,roll,pitch,yaw,vx,vy,vz,wx,wy,wz,"
                  << "lin_ax,lin_ay,lin_az,ang_ax,ang_ay,ang_az,"
                  << "depth_at_cg,surface_z_at_cg,in_water,fluid_vx,fluid_vy,fluid_vz,"
                  << "applied_fx,applied_fy,applied_fz,"
                  << "buoy_fx,buoy_fy,buoy_fz,buoy_tx,buoy_ty,buoy_tz,"
                  << "form_drag_fx,form_drag_fy,form_drag_fz,form_drag_tx,form_drag_ty,form_drag_tz,"
                  << "skin_drag_fx,skin_drag_fy,skin_drag_fz,skin_drag_tx,skin_drag_ty,skin_drag_tz,"
                  << "hydro_fx,hydro_fy,hydro_fz,hydro_tx,hydro_ty,hydro_tz,"
                  << "wetted_surface,submerged_volume,mass,volume,surface,"
                  << "throttle,prop0_sp,prop1_sp,prop2_sp,prop3_sp,"
                  << "prop0_thrust,prop1_thrust,prop2_thrust,prop3_thrust,total_prop_thrust\n";
        hydroLog_ << std::fixed << std::setprecision(9);
        hydroLog_ << std::unitbuf;
        std::cout << "[HYDRO_LOG] Writing hydrodynamics debug data to " << hydroLogPath_
                  << " every " << hydroLogStride_ << " step(s)" << std::endl;
    }

    std::cout << "========================================" << std::endl;
    std::cout << "Building Teleh4z Ocean Velocity Control Test Scenario" << std::endl;
    std::cout << "Mix gains: roll=" << mixRollGain_
              << " pitch=" << mixPitchGain_
              << " yaw=" << mixYawGain_ << std::endl;
    std::cout << "Attitude filters: desired=" << desAttitudeFilter_
              << " output=" << attitudeOutputFilter_ << std::endl;
    std::cout << "Attitude D limits: roll=" << attitudeRollDLimit_
              << " pitch=" << attitudePitchDLimit_ << std::endl;
    std::cout << "Attitude D source: " << (attitudeGyroD_ ? "GYRO" : "ERROR") << std::endl;
    std::cout << "Yaw tilt guard: start=" << yawTiltGuardStart_ * 180.0 / M_PI
              << " deg end=" << yawTiltGuardEnd_ * 180.0 / M_PI << " deg" << std::endl;
    std::cout << "========================================" << std::endl;

    // ====== Materials ======
    CreateMaterial("CarbonFiber", 800.0, 0.3);
    CreateMaterial("Plastic", 500.0, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Fiberglass", 1500.0, 0.4);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.3);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);
    SetMaterialsInteraction("CarbonFiber", "Ground", 0.5, 0.3);

    // ====== Looks ======
    CreateLook("body_color", sf::Color::RGB(0.15f, 0.15f, 0.15f), 0.4f, 0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f, 0.9f, 0.2f), 0.5f, 0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f, 0.2f, 0.2f), 0.3f, 0.5f);
    CreateLook("propeller_red", sf::Color::RGB(0.6f, 0.1f, 0.1f), 0.3f, 0.3f);
    CreateLook("propeller_blue", sf::Color::RGB(0.1f, 0.2f, 0.6f), 0.3f, 0.3f);
    CreateLook("propeller_water", sf::Color::RGB(0.1f, 0.1f, 0.1f), 0.2f, 0.8f);
    CreateLook("ground_color", sf::Color::RGB(0.4f, 0.35f, 0.3f), 0.8f, 0.0f);

    // ====== Environment ======
    sf::Scalar waveHeight = 0.3;
    if (const char* env = std::getenv("SF_WAVE_HEIGHT")) {
        waveHeight = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    EnableOcean(waveHeight);
    getOcean()->setWaterType(0.25);

    // Set sun position
    getAtmosphere()->SetSunPosition(0.0, 60.0);

    getNED()->Init(41.77737, 3.03376, 0.0);

    sf::Plane* seabed = new sf::Plane("Seabed", 100.0, "Ground", "ground_color");
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0, 0, 10.0)));

    std::cout << "Ocean enabled with wave height " << waveHeight
              << " m. Robot starts with folded arms and motors killed." << std::endl;

    // // === 起降平台（原点，实心正方形） ===
    //     sf::Obstacle* landingPad = new sf::Obstacle("LandingPad",
    //         sf::Vector3(1.5, 1.5, 0.2), sf::I4(), "Foam", "Wood");
    //     AddStaticEntity(landingPad, sf::Transform(sf::IQ(), sf::Vector3(0.0, 0.0, 0.0)));

    // ====== Build Robot Manually ======
    std::cout << "Building robot manually..." << std::endl;

    // Match Teleh4zGamepadControlTest: body, buoyancy shell, and arms all
    // participate in floating physics.
    sf::BodyPhysicsSettings bodyPhy;
    bodyPhy.mode = sf::BodyPhysicsMode::FLOATING;
    bodyPhy.collisions = true;
    bodyPhy.buoyancy = true;

    sf::BodyPhysicsSettings armPhy;
    armPhy.mode = sf::BodyPhysicsMode::FLOATING;
    armPhy.collisions = true;
    armPhy.buoyancy = true;

    const bool hasGraphics = sf::SimulationApp::getApp() && sf::SimulationApp::getApp()->hasGraphics();
    const std::string dataPath = sf::GetDataPath();
    auto makePolyhedron = [&](const std::string& name,
                              const sf::BodyPhysicsSettings& settings,
                              const std::string& graphicsMesh,
                              const std::string& physicsMesh,
                              const std::string& material,
                              const std::string& look) {
        if (hasGraphics) {
            return new sf::Polyhedron(
                name, settings,
                graphicsMesh, sf::Scalar(1.0), sf::I4(),
                physicsMesh, sf::Scalar(1.0), sf::I4(),
                material, look
            );
        }

        return new sf::Polyhedron(
            name, settings,
            physicsMesh, sf::Scalar(1.0), sf::I4(),
            material, look
        );
    };

    // Create main body
    sf::Polyhedron* bodyMain = makePolyhedron(
        "body_main",
        bodyPhy,
        dataPath + "teleh4z_body.obj",
        dataPath + "teleh4z_body.obj",
        "CarbonFiber",
        "body_color"
    );

    // Create buoyancy shell (visual only in this demo)
    sf::Polyhedron* buoyancyShell = makePolyhedron(
        "buoyancy_shell",
        bodyPhy,
        dataPath + "teleh4z_buoyancy_shell.obj",
        dataPath + "teleh4z_buoyancy_shell.obj",
        "Plastic",
        "buoyancy_shell"
    );

    // Create Compound as base_link
    sf::Compound* baseLink = new sf::Compound("base_link", bodyPhy, bodyMain, sf::I4());
    baseLink->AddExternalPart(buoyancyShell, sf::I4());
    baseLink_ = baseLink;

    {
        const sf::Vector3 cgInOrigin = -baseLink->getCG2OTransform().getOrigin();
        const sf::Vector3 cbInOrigin = baseLink->getCG2OTransform().inverse() * baseLink->getCB();
        std::cout << "[BUOYANCY] base mass=" << baseLink->getMass()
                  << " volume=" << baseLink->getVolume()
                  << " neutral_mass=" << baseLink->getVolume() * getOcean()->getLiquid().density
                  << " cg_origin=(" << cgInOrigin.x() << ", " << cgInOrigin.y() << ", " << cgInOrigin.z() << ")"
                  << " cb_origin=(" << cbInOrigin.x() << ", " << cbInOrigin.y() << ", " << cbInOrigin.z() << ")"
                  << " cb_minus_cg_z=" << cbInOrigin.z() - cgInOrigin.z()
                  << std::endl;
    }

    // Create arms
    sf::Polyhedron* armLeft = makePolyhedron(
        "arm_left_link",
        armPhy,
        dataPath + "teleh4z_arm_left.obj",
        dataPath + "teleh4z_arm_left.obj",
        "CarbonFiber",
        "arm_color"
    );

    sf::Polyhedron* armRight = makePolyhedron(
        "arm_right_link",
        armPhy,
        dataPath + "teleh4z_arm_right.obj",
        dataPath + "teleh4z_arm_right.obj",
        "CarbonFiber",
        "arm_color"
    );

    // Collect other links
    std::vector<sf::SolidEntity*> otherLinks;
    otherLinks.push_back(armLeft);
    otherLinks.push_back(armRight);

    // Create robot
    robot_ = new sf::FeatherstoneRobot("teleh4z", false);

    // Define links
    robot_->DefineLinks(baseLink, otherLinks, false);

    // Define revolute joints for folding arms.
    // Joint angle = 0 -> folded, M_PI_2 -> deployed.
    robot_->DefineRevoluteJoint(
        "arm_left_joint",
        "base_link", "arm_left_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, 0.0445, 0.0705)),
        sf::Vector3(1.0, 0.0, 0.0),
        std::make_pair(ARM_FOLDED_ANGLE, ARM_DEPLOYED_ANGLE)
    );

    robot_->DefineRevoluteJoint(
        "arm_right_joint",
        "base_link", "arm_right_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, -0.0445, 0.0705)),
        sf::Vector3(-1.0, 0.0, 0.0),
        std::make_pair(ARM_FOLDED_ANGLE, ARM_DEPLOYED_ANGLE)
    );

    // Build kinematic structure
    robot_->BuildKinematicStructure();

    // Create servo actuators for arm folding
    armLeftServo_ = new sf::Servo("arm_left_servo", 0.6, 0.6, 5.0);
    armRightServo_ = new sf::Servo("arm_right_servo", 0.6, 0.6, 5.0);
    armLeftServo_->setControlMode(sf::ServoControlMode::POSITION);
    armRightServo_->setControlMode(sf::ServoControlMode::POSITION);

    robot_->AddJointActuator(armLeftServo_, "arm_left_joint");
    robot_->AddJointActuator(armRightServo_, "arm_right_joint");

    armLeftServo_->setMaxVelocity(1.2);
    armRightServo_->setMaxVelocity(1.2);

    // Start in folded position. Use Button 5 to deploy before arming.
    armLeftServo_->setDesiredPosition(ARM_FOLDED_ANGLE);
    armRightServo_->setDesiredPosition(ARM_FOLDED_ANGLE);

    std::cout << "Arms configured as revolute joints with servo control (folded)" << std::endl;

    // ====== Create Propellers ======
    std::cout << "Creating propellers..." << std::endl;

    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SURFACE;
    propPhy.collisions = false;
    propPhy.buoyancy = false;

    // Create propeller meshes
    const sf::Scalar propellerMeshScale = PROPELLER_DIAMETER / sf::Scalar(0.2);
    std::shared_ptr<sf::Polyhedron> propellerMesh1 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftfront", propPhy,
        sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(),
        "Fiberglass", "propeller_red"
    );
    std::shared_ptr<sf::Polyhedron> propellerMesh2 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftback", propPhy,
        sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(),
        "Fiberglass", "propeller_blue"
    );
    std::shared_ptr<sf::Polyhedron> propellerMesh3 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightfront", propPhy,
        sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(),
        "Fiberglass", "propeller_blue"
    );
    std::shared_ptr<sf::Polyhedron> propellerMesh4 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightback", propPhy,
        sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(),
        "Fiberglass", "propeller_red"
    );

    // Create rotor and thrust models
    auto rotorModel = std::make_shared<sf::MechanicalPI>(0.005, 8.0, 3.0, 2.0);
    // X quadrotor spin layout: diagonals share the same handedness so yaw
    // mixing changes the balance between clockwise/counter-clockwise rotors.
    auto thrustModel1 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 1000.0);   // 右旋
    auto thrustModel2 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, false, 1000.0);  // 左旋
    auto thrustModel3 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, false, 1000.0);  // 左旋
    auto thrustModel4 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 1000.0);   // 右旋

    // Resize vector
    props_.resize(4, nullptr);

    // Create propellers - normalizedSetpoint=false so 0..100 maps to 0..1 air command.
    // The deployed propellers are mounted face-down, so reverse only the final
    // force axis. The controller setpoint sign remains unchanged.
    constexpr bool kFaceDownForceDirection = true;
    props_[0] = new sf::HybridPropellerManager(
        "prop_left_front", propellerMesh1, PROPELLER_DIAMETER,
        100, 1, MAX_SETPOINT_AIR,
        rotorModel, thrustModel1, MAX_SETPOINT_WATER,
        true, false, false, kFaceDownForceDirection
    );
    props_[1] = new sf::HybridPropellerManager(
        "prop_left_back", propellerMesh2, PROPELLER_DIAMETER,
        100, 1, MAX_SETPOINT_AIR,
        rotorModel, thrustModel2, MAX_SETPOINT_WATER,
        false, false, false, kFaceDownForceDirection
    );
    props_[2] = new sf::HybridPropellerManager(
        "prop_right_front", propellerMesh3, PROPELLER_DIAMETER,
        100, 1, MAX_SETPOINT_AIR,
        rotorModel, thrustModel3, MAX_SETPOINT_WATER,
        false, false, false, kFaceDownForceDirection
    );
    props_[3] = new sf::HybridPropellerManager(
        "prop_right_back", propellerMesh4, PROPELLER_DIAMETER,
        100, 1, MAX_SETPOINT_AIR,
        rotorModel, thrustModel4, MAX_SETPOINT_WATER,
        true, false, false, kFaceDownForceDirection
    );

    // Mount propellers to arm links. The left and right arms are deployed with
    // opposite joint axes, so their propeller mount rotations must be mirrored.
    // Original thrust direction: +X (propeller local frame).
    sf::Quaternion propRotLeft(-M_PI_2, 0, 0);
    sf::Quaternion propRotRight(M_PI_2, 0, 0);

    sf::Transform propLeftFront = sf::Transform(
        propRotLeft,
        sf::Vector3(0.078168, -0.01, -0.084774)
    );
    sf::Transform propLeftBack = sf::Transform(
        propRotLeft,
        sf::Vector3(-0.113577, -0.01, -0.084774)
    );
    sf::Transform propRightFront = sf::Transform(
        propRotRight,
        sf::Vector3(0.078168, 0.01, -0.084774)
    );
    sf::Transform propRightBack = sf::Transform(
        propRotRight,
        sf::Vector3(-0.113577, 0.01, -0.084774)
    );

    robot_->AddLinkActuator(props_[0], "arm_left_link", propLeftFront);
    robot_->AddLinkActuator(props_[1], "arm_left_link", propLeftBack);
    robot_->AddLinkActuator(props_[2], "arm_right_link", propRightFront);
    robot_->AddLinkActuator(props_[3], "arm_right_link", propRightBack);

    // Initialize setpoints to 0
    for (int i = 0; i < 4; i++) {
        props_[i]->setSetpoint(0.0);
    }

    std::cout << "Propellers created and attached!" << std::endl;

    // ====== Create Rear-Bottom Underwater Thrusters ======
    sf::BodyPhysicsSettings waterPropPhy;
    waterPropPhy.mode = sf::BodyPhysicsMode::SUBMERGED;
    waterPropPhy.collisions = false;
    waterPropPhy.buoyancy = false;

    std::shared_ptr<sf::Polyhedron> waterPropeller = std::make_shared<sf::Polyhedron>(
        "rear_bottom_propeller",
        waterPropPhy,
        sf::GetDataPath() + "teleh4z_waterprop.obj",
        sf::Scalar(1.0),
        sf::I4(),
        "Aluminium",
        "propeller_water"
    );

    std::shared_ptr<sf::FirstOrder> leftWaterRotorModel =
        std::make_shared<sf::FirstOrder>(kWaterThrusterTau);
    std::shared_ptr<sf::FirstOrder> rightWaterRotorModel =
        std::make_shared<sf::FirstOrder>(kWaterThrusterTau);
    std::shared_ptr<sf::QuadraticThrust> leftWaterThrustModel =
        std::make_shared<sf::QuadraticThrust>(kWaterThrustCoefficient);
    std::shared_ptr<sf::QuadraticThrust> rightWaterThrustModel =
        std::make_shared<sf::QuadraticThrust>(kWaterThrustCoefficient);

    rearBottomThrusterLeft_ = new sf::Thruster(
        "ThrusterRearBottomLeft",
        waterPropeller,
        leftWaterRotorModel,
        leftWaterThrustModel,
        0.1,
        true,
        3500.0,
        false,
        true
    );

    rearBottomThrusterRight_ = new sf::Thruster(
        "ThrusterRearBottomRight",
        waterPropeller,
        rightWaterRotorModel,
        rightWaterThrustModel,
        0.1,
        true,
        3500.0,
        false,
        true
    );

    robot_->AddLinkActuator(
        rearBottomThrusterLeft_,
        "base_link",
        sf::Transform(sf::IQ(), sf::Vector3(kRearBottomThrusterX, kRearBottomThrusterY, kRearBottomThrusterZ))
    );
    robot_->AddLinkActuator(
        rearBottomThrusterRight_,
        "base_link",
        sf::Transform(sf::IQ(), sf::Vector3(kRearBottomThrusterX, -kRearBottomThrusterY, kRearBottomThrusterZ))
    );
    stopMarineThrusters();

    std::cout << "Rear-bottom underwater thrusters attached at x=" << kRearBottomThrusterX
              << " y=+/-" << kRearBottomThrusterY
              << " z=" << kRearBottomThrusterZ << std::endl;

    // Create IMU sensor
    imu_ = new sf::IMU("imu");
    robot_->AddLinkSensor(imu_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));

    // Add robot to simulation
    // Stonefish convention in these tests: z=0 is the sea surface, z>0 is water.
    // Start above the sea surface for drop-entry tests.
    const sf::Scalar spawnZ = -1.0;
    AddRobot(robot_, sf::Transform(sf::Quaternion(0.0, M_PI, 0.0), sf::Vector3(0.0, 0.0, spawnZ)));
    std::cout << "Robot placed above sea surface at root z = " << spawnZ << std::endl;

    if (baseLink_ && getOcean()) {
        const sf::Vector3 basePos = baseLink_->getCGTransform().getOrigin();
        const sf::Scalar depthAtBase = getOcean()->GetDepth(basePos);
        const sf::Scalar surfaceZAtBase = basePos.z() - depthAtBase;
        std::cout << "[SPAWN] root_z=" << spawnZ
                  << " base_cg_z=" << basePos.z()
                  << " surface_z=" << surfaceZAtBase
                  << " depth=" << depthAtBase
                  << " in_water=" << (depthAtBase > sf::Scalar(0) ? 1 : 0)
                  << std::endl;
    }

    // Solve initial conditions
    std::cout << "Solving initial conditions..." << std::endl;
    SolveICProblem();

    std::cout << "========================================" << std::endl;
    std::cout << "Velocity Control Scenario build complete!" << std::endl;
    std::cout << "========================================" << std::endl;
}

void Teleh4zOceanVelocityControlTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if (!robot_) return;

    // 获取 FeatherstoneRobot 的多体系统
    sf::FeatherstoneEntity* dynamics = robot_->getDynamics();

    // 获取机器人状态
    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    sf::Quaternion q = pose.getRotation();
    sf::Vector3 modelEuler = quatToEuler(q);
    sf::Vector3 euler = modelEulerToRobotEuler(modelEuler);

    // 获取 base_link 实体以获取速度
    sf::SolidEntity* main_body = (sf::SolidEntity*)getEntity("base_link");
    if (!main_body) {
        main_body = baseLink_;
    }
    sf::Vector3 linearVel(0, 0, 0);
    sf::Vector3 angularVel(0, 0, 0);
    if (main_body) {
        linearVel = main_body->getLinearVelocity();
        angularVel = main_body->getAngularVelocity();
    }

    sf::Scalar verticalVel = 0.0;
    if (dynamics) {
        btMultiBody* multiBody = dynamics->getMultiBody();
        if (multiBody) {
            btVector3 baseVel = multiBody->getBaseVel();
            linearVel = sf::Vector3(baseVel.x(), baseVel.y(), baseVel.z());
            verticalVel = linearVel.z();
            btVector3 omega = multiBody->getBaseOmega();
            angularVel = sf::Vector3(omega.x(), omega.y(), omega.z());
        }
    }

    if (!yawTargetInitialized_) {
        targetYaw_ = euler.z();
        controlTargetYaw_ = targetYaw_;
        yawTargetInitialized_ = true;
    }

    // 计算仿真时间
    simulationTime_ += dt;

    if (autoTestEnabled_ && simulationTime_ >= autoTestDuration_) {
        std::cout << "[AUTOTEST] Completed at t=" << simulationTime_ << "s" << std::endl;
        if (altitudeLog_.is_open()) {
            altitudeLog_.close();
        }
        if (hydroLog_.is_open()) {
            hydroLog_.close();
        }
        StopSimulation();
        std::exit(0);
        return;
    }

    if (vehicleMode_ == VehicleMode::MARINE) {
        std::string reason;
        if (!isMarineModeAllowed(&reason)) {
            stopMarineThrusters();
            if (stepCounter_ % 50 == 0) {
                std::cout << "[MODE] Marine mode holding stopped: " << reason << std::endl;
            }
        } else {
            applyMarineCommand();
        }

        applyMix(0, 0, 0, 0);
        for (auto* prop : props_) {
            if (prop) {
                prop->ForceStop();
            }
        }
        setVelocityCommand(0, 0, 0, 0);
        logHydroSample(main_body, pos, linearVel, angularVel, euler, dt, 0.0);

        if (stepCounter_ % 100 == 0) {
            std::cout << "[MARINE] Pos=(" << pos.x() << ", " << pos.y() << ", " << pos.z() << ")"
                      << " Setpoint: L=" << marineLeftSetpoint_
                      << " R=" << marineRightSetpoint_
                      << " Thrust: L=" << (rearBottomThrusterLeft_ ? rearBottomThrusterLeft_->getThrust() : 0.0)
                      << "N R=" << (rearBottomThrusterRight_ ? rearBottomThrusterRight_->getThrust() : 0.0)
                      << "N" << std::endl;
        }

        stepCounter_++;
        return;
    }

    stopMarineThrusters();

    // ====== 熄火检查（最先执行，参考 FluidDynamicsTest 模式）======
    if (isKilled()) {
        applyMix(0, 0, 0, 0);
        stopMarineThrusters();
        for (auto* prop : props_) {
            if (prop) {
                prop->ForceStop();
            }
        }
        stabilizeKilledRobotOnGround(pos);
        setVelocityCommand(0, 0, 0, 0);
        if (stepCounter_ % 50 == 0) {
            std::cout << "[CTRL] KILLED ("
                      << (tiltKilled_ ? "Tilt Protection" : "Manual Kill")
                      << ") Pos=(" << pos.x() << ", " << pos.y() << ", " << pos.z() << ")"
                      << " Vel=(" << linearVel.x() << ", " << linearVel.y() << ", " << linearVel.z() << ")"
                      << " Arms=" << (armsFolded_ ? "FOLDED" : "DEPLOYED")
                      << std::endl;
        }
        logHydroSample(main_body, pos, linearVel, angularVel, euler, dt, 0.0);
        stepCounter_++;
        return;
    }

    if (targetStepEnabled_ && !targetStepApplied_ && simulationTime_ >= targetStepTime_) {
        targetAlt_ = -targetStepHeight_;
        targetStepApplied_ = true;
        std::cout << "[AUTOTEST] Target height step to " << targetStepHeight_
                  << "m at t=" << simulationTime_ << "s" << std::endl;
    }
    if (targetXYStepEnabled_ && !targetXYStepApplied_ && simulationTime_ >= targetXYStepTime_) {
        targetX_ = targetXYStepX_;
        targetY_ = targetXYStepY_;
        targetXYStepApplied_ = true;
        std::cout << "[AUTOTEST] Target XY step to (" << targetX_ << ", " << targetY_
                  << ") at t=" << simulationTime_ << "s" << std::endl;
    }
    if (targetYawStepEnabled_ && !targetYawStepApplied_ && simulationTime_ >= targetYawStepTime_) {
        targetYaw_ = wrapPi(targetYawStep_);
        targetYawStepApplied_ = true;
        std::cout << "[AUTOTEST] Target yaw step to " << targetYaw_ * 180 / M_PI
                  << "deg at t=" << simulationTime_ << "s" << std::endl;
    }

    targetAlt_ = clampScalar(targetAlt_ - cmdVertical_ * dt, sf::Scalar(-2.0), sf::Scalar(2.0));
    if (std::abs(cmdYawRate_) > sf::Scalar(1e-4)) {
        targetYaw_ = wrapPi(targetYaw_ + cmdYawRate_ * dt);
    }

    targetX_ = pos.x();
    targetY_ = pos.y();
    controlTargetX_ = targetX_;
    controlTargetY_ = targetY_;
    controlTargetAlt_ = slewTarget(controlTargetAlt_, targetAlt_, altitudeTargetRate_, dt);
    controlTargetYaw_ = wrapPi(controlTargetYaw_ + clampScalar(
        wrapPi(targetYaw_ - controlTargetYaw_),
        -yawTargetRateLimit_ * dt,
        yawTargetRateLimit_ * dt));

    // ====== 延时启动 ======
    if (!motorEnabled_) {
        // 电机未启用，所有推进器设为 0
        applyMix(0, 0, 0, 0);
        logFlightSample(sf::Vector3(controlTargetX_, controlTargetY_, controlTargetAlt_),
                        pos, linearVel, angularVel, euler,
                        pos.z() - controlTargetAlt_, 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0, 0.0,
                        0.0, 0.0);
        logHydroSample(main_body, pos, linearVel, angularVel, euler, dt, 0.0);
        if (stepCounter_ % 100 == 0) {
            std::cout << "[CTRL] Motors disabled, waiting " << (startupDelay_ - (simulationTime_ - motorEnableRequestTime_)) << "s"
                      << " Roll=" << euler.x() * 180 / M_PI << " deg"
                      << " (model " << modelEuler.x() * 180 / M_PI << " deg)"
                      << " Pitch=" << euler.y() * 180 / M_PI << " deg"
                      << " Yaw=" << euler.z() * 180 / M_PI << " deg"
                      << std::endl;
        }
        if (simulationTime_ - motorEnableRequestTime_ >= startupDelay_) {
            motorEnabled_ = true;
            controlTargetX_ = pos.x();
            controlTargetY_ = pos.y();
            controlTargetYaw_ = euler.z();
            std::cout << "[CTRL] Motors ENABLED at t=" << simulationTime_ << "s"
                      << " Roll=" << euler.x() * 180 / M_PI << " deg"
                      << " (model " << modelEuler.x() * 180 / M_PI << " deg)"
                      << " Pitch=" << euler.y() * 180 / M_PI << " deg"
                      << std::endl;
            // 重置 PID 控制器
            pidAlt_.reset();
            pidPosX_.reset();
            pidPosY_.reset();
            pidRoll_.reset();
            pidPitch_.reset();
            pidYawRate_.reset();
            lastRollOut_ = 0.0;
            lastPitchOut_ = 0.0;
            lastYawOut_ = 0.0;
            lastDesRoll_ = 0.0;
            lastDesPitch_ = 0.0;
        }
        stepCounter_++;
        return;
    }

    // 打印初始姿态调试信息
    if (stepCounter_ < 10) {
        std::cout << "[DEBUG] Step " << stepCounter_
                  << " Roll=" << euler.x() << " (" << euler.x() * 180 / M_PI << " deg)"
                  << " Pitch=" << euler.y() << " (" << euler.y() * 180 / M_PI << " deg)"
                  << " Yaw=" << euler.z() << " (" << euler.z() * 180 / M_PI << " deg)"
                  << std::endl;
    }

    // 使用 Z 轴分量判断机器人是否翻转（更鲁棒，不受 yaw 影响）
    // 机器人正常时，Z 轴（机体坐标系）在世界坐标系中应指向上方或下方
    // 通过 Transform 的 basis 计算机体 Z 轴在世界坐标系中的方向
    sf::Transform poseTrans = pose;
    sf::Vector3 bodyZ = poseTrans.getBasis().getColumn(2);  // 机体 Z 轴在世界坐标系中的方向
    sf::Scalar tiltAngle = std::acos(std::abs(bodyZ.z()));  // 与垂直方向的夹角

    // 调试输出
    if (stepCounter_ % 100 == 0) {
        std::cout << "[TILT] bodyZ=(" << bodyZ.x() << ", " << bodyZ.y() << ", " << bodyZ.z() << ")"
                  << " tiltAngle=" << tiltAngle * 180 / M_PI << " deg" << std::endl;
    }

    if (tiltAngle > sf::Scalar(30.0 * M_PI / 180.0)) {
        tiltKilled_ = true;
        motorEnabled_ = false;
        applyMix(0, 0, 0, 0);
        stopMarineThrusters();
        for (auto* prop : props_) {
            if (prop) {
                prop->ForceStop();
            }
        }
        stabilizeKilledRobotOnGround(pos);
        logFlightSample(sf::Vector3(controlTargetX_, controlTargetY_, controlTargetAlt_),
                        pos, linearVel, angularVel, euler,
                        pos.z() - controlTargetAlt_, 0.0, 0.0,
                        0.0, 0.0, 0.0, tiltAngle, 0.0,
                        0.0, 0.0);
        logHydroSample(main_body, pos, linearVel, angularVel, euler, dt, 0.0);
        std::cout << "[CTRL] TRIGGERED TILT PROTECTION! TiltAngle=" << tiltAngle * 180 / M_PI
                  << " deg, bodyZ=(" << bodyZ.x() << "," << bodyZ.y() << "," << bodyZ.z() << ")"
                  << " MOTORS OFF." << std::endl;
        stepCounter_++;
        return;
    }

    // ====== 高度 PID ======
    sf::Scalar altErr = pos.z() - controlTargetAlt_;
    // 高度误差限幅到 ±2m
    altErr = std::max(sf::Scalar(-2.0), std::min(sf::Scalar(2.0), altErr));
    sf::Scalar altOut = pidAlt_.step(altErr, dt);
    // 积分限幅
    pidAlt_.integ = std::max(sf::Scalar(-2.0), std::min(sf::Scalar(2.0), pidAlt_.integ));

    sf::Scalar dampingScale = sf::Scalar(1.0)
        - std::min(sf::Scalar(1.0), std::abs(altErr) / verticalDampingBand_);
    sf::Scalar throttle = hoverSetpoint_ + altOut + dampingScale * verticalDamping_ * verticalVel;
    // 限幅 throttle，地面试验先限制在低油门范围，避免启动瞬间满油门。
    throttle = clampScalar(throttle, minSp_, maxSp_);

    // 调试输出
    if (stepCounter_ < 20) {
        std::cout << "[PID] altErr=" << altErr
                  << " altOut=" << altOut
                  << " integ=" << pidAlt_.integ
                  << " verticalVel=" << verticalVel
                  << " prev=" << pidAlt_.prev
                  << " throttle=" << throttle << std::endl;
    }

    // ====== 速度环 (body velocity command -> desired roll/pitch) ======
    sf::Scalar desPitch = 0.0;
    sf::Scalar desRoll = 0.0;
    auto applyYawCompensation = [this, &euler](sf::Scalar pitchCmdWorld, sf::Scalar rollCmdWorld,
                                                sf::Scalar& pitchCmd, sf::Scalar& rollCmd) {
        if (xyYawCompensation_) {
            sf::Scalar yawRel = wrapPi(euler.z() - sf::Scalar(M_PI));
            sf::Scalar c = std::cos(yawRel);
            sf::Scalar s = std::sin(yawRel);
            pitchCmd = c * pitchCmdWorld - s * rollCmdWorld;
            rollCmd = s * pitchCmdWorld + c * rollCmdWorld;
        } else {
            pitchCmd = pitchCmdWorld;
            rollCmd = rollCmdWorld;
        }
    };

    sf::Scalar yawRel = wrapPi(euler.z() - sf::Scalar(M_PI));
    sf::Scalar c = std::cos(yawRel);
    sf::Scalar s = std::sin(yawRel);
    sf::Scalar cmdWorldVx = c * cmdForward_ - s * cmdRight_;
    sf::Scalar cmdWorldVy = s * cmdForward_ + c * cmdRight_;
    sf::Scalar vxErr = cmdWorldVx - linearVel.x();
    sf::Scalar vyErr = cmdWorldVy - linearVel.y();
    sf::Scalar pitchCmdWorld = velocityKpX_ * vxErr;
    sf::Scalar rollCmdWorld = -velocityKpY_ * vyErr;
    applyYawCompensation(pitchCmdWorld, rollCmdWorld, desPitch, desRoll);

    // 积分限幅
    pidPosX_.integ = clampScalar(pidPosX_.integ, sf::Scalar(-0.5), sf::Scalar(0.5));
    pidPosY_.integ = clampScalar(pidPosY_.integ, sf::Scalar(-0.5), sf::Scalar(0.5));

    // 最大倾角限制（约 20°）
    desPitch = clampScalar(desPitch, -maxTilt_, maxTilt_);
    desRoll = clampScalar(desRoll, -maxTilt_, maxTilt_);
    desRoll = desAttitudeFilter_ * lastDesRoll_
        + (sf::Scalar(1.0) - desAttitudeFilter_) * desRoll;
    desPitch = desAttitudeFilter_ * lastDesPitch_
        + (sf::Scalar(1.0) - desAttitudeFilter_) * desPitch;
    lastDesRoll_ = desRoll;
    lastDesPitch_ = desPitch;

    // ====== 姿态 PID ======
    sf::Scalar rollOut = 0.0;
    sf::Scalar pitchOut = 0.0;
    sf::Scalar yawOut = 0.0;
    if (controlMode_ != FlightControlMode::ALT_ONLY) {
        // Use target-current error so attitude correction is negative feedback in
        // the imported robot frame.
        sf::Scalar rollErr = desRoll - euler.x();
        sf::Scalar pitchErr = euler.y() - desPitch;
        if (std::abs(rollErr) < attitudeDeadband_) rollErr = 0.0;
        if (std::abs(pitchErr) < attitudeDeadband_) pitchErr = 0.0;
        if (attitudeGyroD_) {
            sf::Vector3 bodyX = pose.getBasis().getColumn(0);
            sf::Vector3 bodyY = pose.getBasis().getColumn(1);
            sf::Scalar rollRate = -angularVel.dot(bodyX);
            sf::Scalar pitchRate = -angularVel.dot(bodyY);
            rollOut = pidRoll_.stepWithDerivative(rollErr, rollRate, dt, attitudeRollDLimit_);
            pitchOut = pidPitch_.stepWithDerivative(pitchErr, pitchRate, dt, attitudePitchDLimit_);
        } else {
            rollOut = pidRoll_.stepWithDLimit(rollErr, dt, attitudeRollDLimit_);
            pitchOut = pidPitch_.stepWithDLimit(pitchErr, dt, attitudePitchDLimit_);
        }
    }
    if (controlMode_ == FlightControlMode::ALT_ATTITUDE_YAWRATE
        || controlMode_ == FlightControlMode::ALT_ATTITUDE_XY_DAMPING
        || controlMode_ == FlightControlMode::ALT_ATTITUDE_XY_YAW
        || controlMode_ == FlightControlMode::FULL_POSITION) {
        sf::Scalar desiredYawRate = 0.0;
        if (std::abs(cmdYawRate_) > sf::Scalar(1e-4)) {
            desiredYawRate = clampScalar(cmdYawRate_, -maxYawRate_, maxYawRate_);
        } else if (controlMode_ == FlightControlMode::ALT_ATTITUDE_XY_YAW
            || controlMode_ == FlightControlMode::FULL_POSITION) {
            desiredYawRate = clampScalar(pidYaw_.step(wrapPi(controlTargetYaw_ - euler.z()), dt),
                                         -maxYawRate_, maxYawRate_);
        }
        yawOut = -pidYawRate_.step(desiredYawRate - angularVel.z(), dt);
    }

    pidRoll_.integ = std::max(sf::Scalar(-0.5), std::min(sf::Scalar(0.5), pidRoll_.integ));
    pidPitch_.integ = std::max(sf::Scalar(-0.5), std::min(sf::Scalar(0.5), pidPitch_.integ));
    pidYaw_.integ = std::max(sf::Scalar(-0.5), std::min(sf::Scalar(0.5), pidYaw_.integ));
    pidYawRate_.integ = std::max(sf::Scalar(-0.5), std::min(sf::Scalar(0.5), pidYawRate_.integ));

    rollOut = clampScalar(rollOut, -maxAttitudeCmd_, maxAttitudeCmd_);
    pitchOut = clampScalar(pitchOut, -maxAttitudeCmd_, maxAttitudeCmd_);
    yawOut = clampScalar(yawOut, -maxYawCmd_, maxYawCmd_);
    if (yawTiltGuardEnd_ > yawTiltGuardStart_ && tiltAngle > yawTiltGuardStart_) {
        sf::Scalar yawScale = (yawTiltGuardEnd_ - tiltAngle) / (yawTiltGuardEnd_ - yawTiltGuardStart_);
        yawOut *= clampScalar(yawScale, sf::Scalar(0.0), sf::Scalar(1.0));
    }
    rollOut = attitudeOutputFilter_ * lastRollOut_
        + (sf::Scalar(1.0) - attitudeOutputFilter_) * rollOut;
    pitchOut = attitudeOutputFilter_ * lastPitchOut_
        + (sf::Scalar(1.0) - attitudeOutputFilter_) * pitchOut;

    lastThrottle_ = throttle;
    lastRollOut_ = rollOut;
    lastPitchOut_ = pitchOut;
    lastYawOut_ = yawOut;

    // 应用混控
    applyMix(throttle, rollOut, pitchOut, yawOut);
    sf::Scalar saturatedCount = 0.0;
    for (sf::Scalar sp : lastPropSetpoints_) {
        if (sp <= minSp_ + sf::Scalar(1e-4) || sp >= maxSp_ - sf::Scalar(1e-4)) {
            saturatedCount += 1.0;
        }
    }
    sf::Scalar saturationRatio = saturatedCount / sf::Scalar(4.0);
    logFlightSample(sf::Vector3(controlTargetX_, controlTargetY_, controlTargetAlt_),
                    pos, linearVel, angularVel, euler,
                    altErr, altOut, throttle,
                    rollOut, pitchOut, yawOut, tiltAngle, saturationRatio,
                    desRoll, desPitch);
    logHydroSample(main_body, pos, linearVel, angularVel, euler, dt, throttle);

    // 打印状态
    if (stepCounter_ % 100 == 0) {
        std::cout << "[Step " << stepCounter_ << "] "
                  << "Pos: (" << pos.x() << ", " << pos.y() << ", " << pos.z() << ") "
                  << "Target: (" << targetX_ << ", " << targetY_ << ", " << targetAlt_ << ") "
                  << "RPY: (" << euler.x() << ", " << euler.y() << ", " << euler.z() << ") "
                  << "Throttle: " << throttle
                  << std::endl;

        // 打印推进器推力
        sf::Scalar totalThrust = 0;
        for (int i = 0; i < 4; i++) {
            if (props_[i]) {
                sf::Scalar t = props_[i]->getThrust();
                sf::Scalar sp = props_[i]->getSetpoint();
                totalThrust += t;
                std::cout << "  Prop[" << i << "]: thrust=" << t << "N, setpoint=" << sp << std::endl;
            }
        }
        std::cout << "  Total thrust: " << totalThrust << "N" << std::endl;

        // 打印机器人总质量和速度
        sf::FeatherstoneEntity* dyn = robot_->getDynamics();
        if (dyn) {
            btMultiBody* mb = dyn->getMultiBody();
            if (mb) {
                btVector3 baseVel = mb->getBaseVel();
                std::cout << "  Robot vel: (" << baseVel.x() << ", " << baseVel.y() << ", " << baseVel.z() << ")" << std::endl;
                std::cout << "  Robot mass: " << mb->getBaseMass() << " kg" << std::endl;
            }
        }

        // 打印混控输出
        std::cout << "  Mix: rollOut=" << rollOut << ", pitchOut=" << pitchOut << ", yawOut=" << yawOut << std::endl;
    }

    // 前20步也打印详细信息
    if (stepCounter_ < 20) {
        sf::Scalar totalThrust = 0;
        for (int i = 0; i < 4; i++) {
            if (props_[i]) {
                sf::Scalar t = props_[i]->getThrust();
                sf::Scalar sp = props_[i]->getSetpoint();
                totalThrust += t;
                std::cout << "  Prop[" << i << "]: thrust=" << t << "N, setpoint=" << sp << std::endl;
            }
        }
        std::cout << "  Total thrust: " << totalThrust << "N" << std::endl;
    }

    stepCounter_++;
}

void Teleh4zOceanVelocityControlTestManager::setPropeller(int index, sf::Scalar setpoint)
{
    if (index >= 0 && index < 4 && props_[index]) {
        props_[index]->setSetpoint(setpoint);
    }
}

sf::Transform Teleh4zOceanVelocityControlTestManager::getRobotPose() const
{
    if (robot_) {
        return robot_->getTransform();
    }
    return sf::Transform::getIdentity();
}

sf::Vector3 Teleh4zOceanVelocityControlTestManager::getRobotEuler() const
{
    return modelEulerToRobotEuler(quatToEuler(getRobotPose().getRotation()));
}

sf::Vector3 Teleh4zOceanVelocityControlTestManager::getRobotLinearVelocity() const
{
    if (robot_ && robot_->getDynamics()) {
        btMultiBody* multiBody = robot_->getDynamics()->getMultiBody();
        if (multiBody) {
            btVector3 baseVel = multiBody->getBaseVel();
            return sf::Vector3(baseVel.x(), baseVel.y(), baseVel.z());
        }
    }
    return sf::Vector3(0.0, 0.0, 0.0);
}

void Teleh4zOceanVelocityControlTestManager::logFlightSample(
    const sf::Vector3& targetPos,
    const sf::Vector3& pos,
    const sf::Vector3& linearVel,
    const sf::Vector3& angularVel,
    const sf::Vector3& euler,
    sf::Scalar altErr,
    sf::Scalar altOut,
    sf::Scalar throttle,
    sf::Scalar rollOut,
    sf::Scalar pitchOut,
    sf::Scalar yawOut,
    sf::Scalar tiltAngle,
    sf::Scalar saturationRatio,
    sf::Scalar desRoll,
    sf::Scalar desPitch)
{
    if (!altitudeLogEnabled_ || !altitudeLog_.is_open()) {
        return;
    }

    altitudeLog_ << simulationTime_ << ','
                 << static_cast<int>(controlMode_) << ','
                 << targetPos.x() << ','
                 << targetPos.y() << ','
                 << -targetPos.z() << ','
                 << controlTargetYaw_ << ','
                 << pos.x() << ','
                 << pos.y() << ','
                 << pos.z() << ','
                 << -pos.z() << ','
                 << linearVel.x() << ','
                 << linearVel.y() << ','
                 << linearVel.z() << ','
                 << angularVel.x() << ','
                 << angularVel.y() << ','
                 << angularVel.z() << ','
                 << euler.x() << ','
                 << euler.y() << ','
                 << euler.z() << ','
                 << desRoll << ','
                 << desPitch << ','
                 << altErr << ','
                 << altOut << ','
                 << throttle << ','
                 << rollOut << ','
                 << pitchOut << ','
                 << yawOut << ','
                 << lastPropSetpoints_[0] << ','
                 << lastPropSetpoints_[1] << ','
                 << lastPropSetpoints_[2] << ','
                 << lastPropSetpoints_[3] << ','
                 << tiltAngle << ','
                 << saturationRatio << ','
                 << (isKilled() ? 1 : 0) << '\n';
}

void Teleh4zOceanVelocityControlTestManager::logHydroSample(
    sf::SolidEntity* body,
    const sf::Vector3& pos,
    const sf::Vector3& linearVel,
    const sf::Vector3& angularVel,
    const sf::Vector3& euler,
    sf::Scalar dt,
    sf::Scalar throttle)
{
    if (!hydroLogEnabled_ || !hydroLog_.is_open()) {
        return;
    }
    if (hydroLogStride_ > 1 && (stepCounter_ % hydroLogStride_) != 0) {
        return;
    }
    if (!body) {
        body = baseLink_;
    }

    sf::Vector3 linAcc(0, 0, 0);
    sf::Vector3 angAcc(0, 0, 0);
    sf::Vector3 appliedForce(0, 0, 0);
    sf::Vector3 buoyF(0, 0, 0);
    sf::Vector3 buoyT(0, 0, 0);
    sf::Vector3 formDragF(0, 0, 0);
    sf::Vector3 formDragT(0, 0, 0);
    sf::Vector3 skinDragF(0, 0, 0);
    sf::Vector3 skinDragT(0, 0, 0);
    sf::Scalar wettedSurface = 0.0;
    sf::Scalar submergedVolume = 0.0;
    sf::Scalar mass = 0.0;
    sf::Scalar volume = 0.0;
    sf::Scalar surface = 0.0;
    int bodyFluidPosition = -1;

    if (body) {
        linAcc = body->getLinearAcceleration();
        angAcc = body->getAngularAcceleration();
        appliedForce = body->getAppliedForce();
        body->getHydrodynamicForces(buoyF, buoyT, formDragF, formDragT, skinDragF, skinDragT);
        wettedSurface = body->getWettedSurface();
        submergedVolume = body->getSubmergedVolume();
        mass = body->getMass();
        volume = body->getVolume();
        surface = body->getSurface();
        if (getOcean()) {
            sf::Vector3 aabbMin;
            sf::Vector3 aabbMax;
            body->getAABB(aabbMin, aabbMax);
            sf::Vector3 d = aabbMax - aabbMin;
            unsigned int underwater = 0;
            auto countCorner = [&](const sf::Vector3& p) {
                if (getOcean()->GetDepth(p) > sf::Scalar(0.0)) {
                    ++underwater;
                }
            };
            countCorner(aabbMin);
            countCorner(aabbMax);
            countCorner(aabbMin + sf::Vector3(d.x(), 0, 0));
            countCorner(aabbMin + sf::Vector3(0, d.y(), 0));
            countCorner(aabbMin + sf::Vector3(d.x(), d.y(), 0));
            countCorner(aabbMin + sf::Vector3(0, 0, d.z()));
            countCorner(aabbMin + sf::Vector3(d.x(), 0, d.z()));
            countCorner(aabbMin + sf::Vector3(0, d.y(), d.z()));
            if (underwater == 0) {
                bodyFluidPosition = static_cast<int>(sf::BodyFluidPosition::OUTSIDE);
            } else if (underwater == 8) {
                bodyFluidPosition = static_cast<int>(sf::BodyFluidPosition::INSIDE);
            } else {
                bodyFluidPosition = static_cast<int>(sf::BodyFluidPosition::CROSSING_SURFACE);
            }
        }
    }

    sf::Scalar depthAtCg = 0.0;
    sf::Scalar surfaceZAtCg = 0.0;
    int inWater = 0;
    sf::Vector3 fluidVel(0, 0, 0);
    if (getOcean()) {
        depthAtCg = getOcean()->GetDepth(pos);
        surfaceZAtCg = pos.z() - depthAtCg;
        inWater = depthAtCg >= sf::Scalar(0.0) ? 1 : 0;
        fluidVel = getOcean()->GetFluidVelocity(pos);
    }

    sf::Vector3 hydroF = buoyF + formDragF + skinDragF;
    sf::Vector3 hydroT = buoyT + formDragT + skinDragT;

    std::array<sf::Scalar, 4> propThrusts{0.0, 0.0, 0.0, 0.0};
    sf::Scalar totalPropThrust = 0.0;
    for (size_t i = 0; i < props_.size() && i < propThrusts.size(); ++i) {
        if (props_[i]) {
            propThrusts[i] = props_[i]->getThrust();
            totalPropThrust += propThrusts[i];
        }
    }

    hydroLog_ << simulationTime_ << ','
              << stepCounter_ << ','
              << dt << ','
              << (isKilled() ? 1 : 0) << ','
              << (motorEnabled_ ? 1 : 0) << ','
              << bodyFluidPosition << ','
              << pos.x() << ','
              << pos.y() << ','
              << pos.z() << ','
              << euler.x() << ','
              << euler.y() << ','
              << euler.z() << ','
              << linearVel.x() << ','
              << linearVel.y() << ','
              << linearVel.z() << ','
              << angularVel.x() << ','
              << angularVel.y() << ','
              << angularVel.z() << ','
              << linAcc.x() << ','
              << linAcc.y() << ','
              << linAcc.z() << ','
              << angAcc.x() << ','
              << angAcc.y() << ','
              << angAcc.z() << ','
              << depthAtCg << ','
              << surfaceZAtCg << ','
              << inWater << ','
              << fluidVel.x() << ','
              << fluidVel.y() << ','
              << fluidVel.z() << ','
              << appliedForce.x() << ','
              << appliedForce.y() << ','
              << appliedForce.z() << ','
              << buoyF.x() << ','
              << buoyF.y() << ','
              << buoyF.z() << ','
              << buoyT.x() << ','
              << buoyT.y() << ','
              << buoyT.z() << ','
              << formDragF.x() << ','
              << formDragF.y() << ','
              << formDragF.z() << ','
              << formDragT.x() << ','
              << formDragT.y() << ','
              << formDragT.z() << ','
              << skinDragF.x() << ','
              << skinDragF.y() << ','
              << skinDragF.z() << ','
              << skinDragT.x() << ','
              << skinDragT.y() << ','
              << skinDragT.z() << ','
              << hydroF.x() << ','
              << hydroF.y() << ','
              << hydroF.z() << ','
              << hydroT.x() << ','
              << hydroT.y() << ','
              << hydroT.z() << ','
              << wettedSurface << ','
              << submergedVolume << ','
              << mass << ','
              << volume << ','
              << surface << ','
              << throttle << ','
              << lastPropSetpoints_[0] << ','
              << lastPropSetpoints_[1] << ','
              << lastPropSetpoints_[2] << ','
              << lastPropSetpoints_[3] << ','
              << propThrusts[0] << ','
              << propThrusts[1] << ','
              << propThrusts[2] << ','
              << propThrusts[3] << ','
              << totalPropThrust << '\n';
}
