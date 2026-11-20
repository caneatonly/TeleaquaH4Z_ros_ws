/*
    Teleh4zZAxisCrossDomainTestManager.cpp
*/

#include "Teleh4zZAxisCrossDomainTestManager.h"
#include "../common/Teleh4zAirPropellerCalibration.h"

#include <actuators/ActuatorDynamics.h>
#include <core/FeatherstoneRobot.h>
#include <core/NED.h>
#include <core/SimulationApp.h>
#include <entities/FeatherstoneEntity.h>
#include <entities/solids/Polyhedron.h>
#include <entities/statics/Plane.h>
#include <utils/SystemUtil.hpp>

#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <ctime>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sys/stat.h>
#include <sys/types.h>

Teleh4zZAxisCrossDomainTestManager::Teleh4zZAxisCrossDomainTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE)
    , baseLink_(nullptr)
    , robot_(nullptr)
    , imu_(nullptr)
    , targetX_(0.0)
    , targetY_(0.0)
    , targetAlt_(0.55)
    , commandedTargetAlt_(0.55)
    , targetRoll_(0.0)
    , targetPitch_(0.0)
    , targetYawRate_(M_PI)
    , minSp_(-1.0)
    , maxSp_(1.0)
    , maxSetpointAir_(31200.0)
    , maxSetpointWater_(700.0)
    , waterThrottleLimit_(0.6)
    , zWater_(1.0)
    , zAir_(-0.70)
    , targetAltRate_(0.25)
    , waterHoldDuration_(5.0)
    , airHoverDuration_(8.0)
    , missionTimer_(0.0)
    , missionState_(ZAxisMissionState::WATER_HOLD)
    , lastInWater_(false)
    , firstModeUpdate_(true)
    , isKilled_(false)
    , autoTestEnabled_(true)
    , debugSinglePropEnabled_(false)
    , csvLogEnabled_(true)
    , csvLogHeaderWritten_(false)
    , stepCounter_(0)
    , debugPropIndex_(-1)
    , simulationTime_(0.0)
    , autoTestDuration_(25.0)
    , lastThrottle_(0.0)
    , debugPropSetpoint_(-0.3)
    , lastLinearVelocity_(0.0, 0.0, 0.0)
    , lastAngularVelocity_(0.0, 0.0, 0.0)
{
    setAirPIDParams();

    if (const char* env = std::getenv("SF_ZAXIS_INITIAL_Z")) zWater_ = std::stod(env);
    if (const char* env = std::getenv("SF_ZAXIS_AIR_Z")) zAir_ = std::stod(env);
    if (const char* env = std::getenv("SF_ZAXIS_TARGET_RATE")) {
        targetAltRate_ = clampScalar(sf::Scalar(std::stod(env)), sf::Scalar(0.02), sf::Scalar(2.0));
    }
    if (const char* env = std::getenv("SF_ZAXIS_HOLD_DURATION")) {
        waterHoldDuration_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_AIR_HOVER_DURATION")) {
        airHoverDuration_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_SETPOINT_AIR")) {
        maxSetpointAir_ = std::max(sf::Scalar(1.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_SETPOINT_WATER")) {
        maxSetpointWater_ = std::max(sf::Scalar(0.001), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_WATER_THROTTLE_LIMIT")) {
        waterThrottleLimit_ = clampScalar(sf::Scalar(std::stod(env)), sf::Scalar(0.05), sf::Scalar(1.0));
    }
    if (const char* env = std::getenv("SF_AUTOTEST_DURATION")) {
        autoTestDuration_ = std::stod(env);
        autoTestEnabled_ = autoTestDuration_ > 0.0;
    }
    if (const char* env = std::getenv("SF_DEBUG_PROP_INDEX")) {
        debugPropIndex_ = std::stoi(env);
        debugSinglePropEnabled_ = debugPropIndex_ >= 0 && debugPropIndex_ < 4;
    }
    if (const char* env = std::getenv("SF_DEBUG_PROP_SETPOINT")) {
        debugPropSetpoint_ = clampScalar(sf::Scalar(std::stod(env)), minSp_, maxSp_);
    }
    if (const char* env = std::getenv("SF_ZAXIS_CSV_LOG")) {
        csvLogEnabled_ = std::stoi(env) != 0;
    }

    targetAlt_ = zWater_;
    commandedTargetAlt_ = targetAlt_;
}

Teleh4zZAxisCrossDomainTestManager::~Teleh4zZAxisCrossDomainTestManager()
{
    closeCsvLog();
}

sf::Scalar Teleh4zZAxisCrossDomainTestManager::clampScalar(sf::Scalar v, sf::Scalar lo, sf::Scalar hi)
{
    return std::max(lo, std::min(hi, v));
}

sf::Scalar Teleh4zZAxisCrossDomainTestManager::wrapPi(sf::Scalar angle)
{
    while (angle > M_PI) angle -= sf::Scalar(2.0 * M_PI);
    while (angle < -M_PI) angle += sf::Scalar(2.0 * M_PI);
    return angle;
}

sf::Vector3 Teleh4zZAxisCrossDomainTestManager::quatToEuler(const sf::Quaternion& q) const
{
    sf::Scalar ysqr = q.y() * q.y();
    sf::Scalar t0 = 2 * (q.w() * q.x() + q.y() * q.z());
    sf::Scalar t1 = 1 - 2 * (q.x() * q.x() + ysqr);
    sf::Scalar roll = std::atan2(t0, t1);
    sf::Scalar t2 = 2 * (q.w() * q.y() - q.z() * q.x());
    t2 = std::max(sf::Scalar(-1), std::min(sf::Scalar(1), t2));
    sf::Scalar pitch = std::asin(t2);
    sf::Scalar t3 = 2 * (q.w() * q.z() + q.x() * q.y());
    sf::Scalar t4 = 1 - 2 * (ysqr + q.z() * q.z());
    sf::Scalar yaw = std::atan2(t3, t4);
    return sf::Vector3(roll, pitch, yaw);
}

sf::Vector3 Teleh4zZAxisCrossDomainTestManager::modelEulerToRobotEuler(const sf::Vector3& modelEuler) const
{
    return sf::Vector3(wrapPi(modelEuler.x() - sf::Scalar(M_PI)), modelEuler.y(), modelEuler.z());
}

void Teleh4zZAxisCrossDomainTestManager::setAirPIDParams()
{
    pidPosX_ = PIDCtrl(0.08, 0.0, 0.18);
    pidPosY_ = PIDCtrl(0.08, 0.0, 0.18);
    pidAlt_ = PIDCtrl(0.5, 1.0, 0.5);
    pidRoll_ = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch_ = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate_ = PIDCtrl(0.2, 0.0, 0.1);
}

void Teleh4zZAxisCrossDomainTestManager::setWaterPIDParams()
{
    pidPosX_ = PIDCtrl(1.0, 0.0, 0.1);
    pidPosY_ = PIDCtrl(1.0, 0.0, 0.1);
    pidAlt_ = PIDCtrl(7.0, 3.5, 0.5);
    pidRoll_ = PIDCtrl(0.4, 0.0, 0.1);
    pidPitch_ = PIDCtrl(0.4, 0.0, 0.1);
    pidYawRate_ = PIDCtrl(0.2, 0.0, 0.1);
}

void Teleh4zZAxisCrossDomainTestManager::resetAllPID()
{
    pidPosX_.reset();
    pidPosY_.reset();
    pidAlt_.reset();
    pidRoll_.reset();
    pidPitch_.reset();
    pidYawRate_.reset();
}

void Teleh4zZAxisCrossDomainTestManager::applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd)
{
    const sf::Scalar kRoll = 1.2;
    const sf::Scalar kPitch = 1.0;
    const sf::Scalar kYaw = 1.8;
    const sf::Scalar frontCollectiveScale = 1.0;
    const sf::Scalar backCollectiveScale = 1.0;

    // Teleh4z X layout:
    // 0 left-front, 1 left-back, 2 right-front, 3 right-back.
    sf::Scalar thrust0 = frontCollectiveScale * th + kRoll * rollCmd - kPitch * pitchCmd - kYaw * yawCmd;
    sf::Scalar thrust1 = backCollectiveScale * th + kRoll * rollCmd + kPitch * pitchCmd + kYaw * yawCmd;
    sf::Scalar thrust2 = frontCollectiveScale * th - kRoll * rollCmd - kPitch * pitchCmd + kYaw * yawCmd;
    sf::Scalar thrust3 = backCollectiveScale * th - kRoll * rollCmd + kPitch * pitchCmd - kYaw * yawCmd;

    std::array<sf::Scalar, 4> sp{
        thrust0,
        thrust1,
        thrust2,
        thrust3
    };

    for (size_t i = 0; i < props_.size() && i < sp.size(); ++i) {
        if (!props_[i]) continue;
        props_[i]->setSetpoint(clampScalar(sp[i], minSp_, maxSp_));
    }
}

void Teleh4zZAxisCrossDomainTestManager::applyDebugSingleProp()
{
    for (size_t i = 0; i < props_.size(); ++i) {
        if (!props_[i]) continue;
        const bool selected = static_cast<int>(i) == debugPropIndex_;
        props_[i]->setSetpoint(selected ? debugPropSetpoint_ : sf::Scalar(0.0));
    }
    lastThrottle_ = debugPropSetpoint_;
}

void Teleh4zZAxisCrossDomainTestManager::logDebugSingleProp(const sf::Vector3& pos, const sf::Vector3& euler) const
{
    std::cout << "[DEBUG_PROP] t=" << simulationTime_
              << " index=" << debugPropIndex_
              << " cmd=" << debugPropSetpoint_
              << " pos=(" << pos.x() << ", " << pos.y() << ", " << pos.z() << ")"
              << " rpy=(" << euler.x() << ", " << euler.y() << ", " << euler.z() << ")";

    for (size_t i = 0; i < props_.size(); ++i) {
        const auto* prop = props_[i];
        if (!prop) continue;
        std::cout << " p" << i
                  << "{sp=" << prop->getSetpoint()
                  << ",om=" << prop->getOmega()
                  << ",T=" << prop->getThrust()
                  << ",Tw=" << prop->getThrusterThrust()
                  << ",Ta=" << prop->getPropellerThrust()
                  << ",sub=" << (prop->getCurrentInWater() ? 1 : 0)
                  << ",ratio=" << prop->getSubmergedRatioFiltered()
                  << "}";
    }
    std::cout << std::endl;
}

void Teleh4zZAxisCrossDomainTestManager::initCsvLog()
{
    closeCsvLog();
    csvLogHeaderWritten_ = false;
    csvLogPath_.clear();
    if (!csvLogEnabled_) return;

    std::string csvDir;
    if (const char* env = std::getenv("SF_ZAXIS_CSV_DIR")) {
        csvDir = env;
    } else {
        std::string dataPath = sf::GetDataPath();
        const std::string dataMarker = "/Tests/Data";
        const size_t markerPos = dataPath.rfind(dataMarker);
        const std::string rootDir = markerPos == std::string::npos
            ? std::string(".")
            : dataPath.substr(0, markerPos);
        csvDir = rootDir + "/Tests/Teleh4zZAxisCrossDomainTest/csv";
    }
    mkdir(csvDir.c_str(), 0775);

    const std::time_t now = std::time(nullptr);
    const std::time_t beijingNow = now + 8 * 60 * 60;
    std::tm tmNow;
    gmtime_r(&beijingNow, &tmNow);
    char timestamp[32];
    std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &tmNow);

    csvLogPath_ = csvDir + "/teleh4z_z_axis_cross_domain_" + timestamp + ".csv";
    csvLog_.open(csvLogPath_, std::ios::out | std::ios::trunc);
    if (!csvLog_) {
        std::cerr << "[CSV] Failed to open " << csvLogPath_ << std::endl;
        csvLogPath_.clear();
        return;
    }

    csvLog_ << "t,"
            << "pos_x,pos_y,pos_z,"
            << "roll,pitch,yaw,"
            << "lin_vx,lin_vy,lin_vz,"
            << "ang_vx,ang_vy,ang_vz,"
            << "lin_ax,lin_ay,lin_az,"
            << "ang_ax,ang_ay,ang_az,"
            << "buoy_x,buoy_y,buoy_z,"
            << "Swet,"
            << "wave_z,"
            << "T1,T2,T3,T4,T_sum,"
            << "RPM1,RPM2,RPM3,RPM4,"
            << "air_RPM1,air_RPM2,air_RPM3,air_RPM4,"
            << "air_current_1,air_current_2,air_current_3,air_current_4,"
            << "air_power_1,air_power_2,air_power_3,air_power_4,"
            << "rho_eff_1,rho_eff_2,rho_eff_3,rho_eff_4,"
            << "rho_ratio_1,rho_ratio_2,rho_ratio_3,rho_ratio_4,"
            << "eff_ratio_1,eff_ratio_2,eff_ratio_3,eff_ratio_4,"
            << "raw_T1,raw_T2,raw_T3,raw_T4,"
            << "water_T1,water_T2,water_T3,water_T4,"
            << "air_T1,air_T2,air_T3,air_T4,"
            << "source,trial_id,condition,z_ref_m,command,"
            << "domain_state,event_label,submersion_ratio,"
            << "control_source,notes";
    csvLog_ << "\n";
    csvLogHeaderWritten_ = true;
    std::cout << "[CSV] Logging Teleh4z Z-axis cross-domain data to " << csvLogPath_ << std::endl;
}

void Teleh4zZAxisCrossDomainTestManager::closeCsvLog()
{
    if (csvLog_.is_open()) {
        csvLog_.flush();
        csvLog_.close();
    }
}

void Teleh4zZAxisCrossDomainTestManager::logCsvRow(sf::Scalar dt,
                                                   const sf::Vector3& pos,
                                                   const sf::Vector3& euler,
                                                   const sf::Vector3& linearVel,
                                                   const sf::Vector3& angularVel,
                                                   sf::Scalar throttle,
                                                   sf::Scalar desRoll,
                                                   sf::Scalar desPitch,
                                                   sf::Scalar rollOut,
                                                   sf::Scalar pitchOut,
                                                   sf::Scalar yawOut,
                                                   sf::Scalar propSubmergedRatio)
{
    if (!csvLog_.is_open() || !csvLogHeaderWritten_) return;

    // --- command label ---
    const char* command = "S0_UNDERWATER_HOVER";
    switch (missionState_) {
        case ZAxisMissionState::WATER_HOLD: command = "S0_UNDERWATER_HOVER"; break;
        case ZAxisMissionState::ASCEND:     command = "S1_CROSS_DOMAIN_ASCEND"; break;
        case ZAxisMissionState::AIR_HOVER:  command = "S2_AIR_HOVER"; break;
    }

    // --- domain state ---
    const char* domainState = "transition";
    if (propSubmergedRatio >= sf::Scalar(0.999))
        domainState = "water";
    else if (propSubmergedRatio <= sf::Scalar(0.001))
        domainState = "air";

    // --- event label ---
    const char* eventLabel = "none";
    if (stepCounter_ == 0) {
        eventLabel = "start";
    } else if (propSubmergedRatio >= sf::Scalar(0.999)) {
        eventLabel = "fully_submerged";
    } else if (propSubmergedRatio <= sf::Scalar(0.001)) {
        eventLabel = (missionState_ == ZAxisMissionState::AIR_HOVER) ? "air_hover" : "fully_emerged";
    } else {
        eventLabel = "contact_surface";
    }

    // --- acceleration (forward difference) ---
    sf::Vector3 linearAccel(0, 0, 0);
    sf::Vector3 angularAccel(0, 0, 0);
    if (dt > sf::Scalar(0)) {
        linearAccel  = (linearVel  - lastLinearVelocity_)  / dt;
        angularAccel = (angularVel - lastAngularVelocity_) / dt;
    }
    lastLinearVelocity_  = linearVel;
    lastAngularVelocity_ = angularVel;

    // --- buoyancy & wetted surface ---
    sf::Vector3 buoyancyForce(0, 0, 0), buoyancyTorque(0, 0, 0);
    sf::Vector3 quadDrag(0, 0, 0), quadDragTorque(0, 0, 0);
    sf::Vector3 linDrag(0, 0, 0), linDragTorque(0, 0, 0);
    sf::Scalar Swet = 0;
    if (baseLink_) {
        baseLink_->getHydrodynamicForces(buoyancyForce, buoyancyTorque,
                                         quadDrag, quadDragTorque,
                                         linDrag, linDragTorque);
        Swet = baseLink_->getWettedSurface();
    }

    // --- wave height at current position ---
    sf::Scalar wave_z = 0.0;
    if (getOcean()) {
        wave_z = getOcean()->GetDepth(sf::Vector3(pos.x(), pos.y(), 0.0));
    }

    // --- per-propeller data ---
    sf::Scalar T[4] = {0, 0, 0, 0}, T_sum = 0;
    sf::Scalar RPM[4] = {0, 0, 0, 0};
    sf::Scalar airRPM[4] = {0, 0, 0, 0};
    sf::Scalar airCurrent[4] = {0, 0, 0, 0};
    sf::Scalar airPower[4] = {0, 0, 0, 0};
    sf::Scalar rho_eff[4] = {0, 0, 0, 0};
    sf::Scalar rho_ratio[4] = {0, 0, 0, 0};
    sf::Scalar eff_ratio[4] = {0, 0, 0, 0};
    sf::Scalar raw_T[4] = {0, 0, 0, 0};
    sf::Scalar water_T[4] = {0, 0, 0, 0};
    sf::Scalar air_T[4] = {0, 0, 0, 0};
    for (size_t i = 0; i < props_.size() && i < 4; ++i) {
        const auto* prop = props_[i];
        if (!prop) continue;
        T[i]       = prop->getThrust();
        T_sum     += T[i];
        RPM[i]     = prop->getOmega() * sf::Scalar(30.0) / sf::Scalar(M_PI);
        airRPM[i] = prop->getAirOmega() * sf::Scalar(30.0) / sf::Scalar(M_PI);
        airCurrent[i] = prop->getAirCurrent();
        airPower[i] = prop->getAirPower();
        rho_eff[i] = prop->getRhoEff();
        rho_ratio[i] = prop->getRhoRatioCorrected();
        eff_ratio[i] = prop->getEffectiveRatio();
        raw_T[i]   = prop->getRawThrust();
        water_T[i] = prop->getThrusterThrust();
        air_T[i]   = prop->getPropellerThrust();
    }

    // --- write CSV row ---
    csvLog_ << std::fixed << std::setprecision(6);
    csvLog_ << simulationTime_ << ","
            // position (world coords)
            << pos.x() << "," << pos.y() << "," << pos.z() << ","
            // attitude (euler)
            << euler.x() << "," << euler.y() << "," << euler.z() << ","
            // linear velocity
            << linearVel.x() << "," << linearVel.y() << "," << linearVel.z() << ","
            // angular velocity
            << angularVel.x() << "," << angularVel.y() << "," << angularVel.z() << ","
            // linear acceleration
            << linearAccel.x() << "," << linearAccel.y() << "," << linearAccel.z() << ","
            // angular acceleration
            << angularAccel.x() << "," << angularAccel.y() << "," << angularAccel.z() << ","
            // buoyancy force
            << buoyancyForce.x() << "," << buoyancyForce.y() << "," << buoyancyForce.z() << ","
            // wetted surface
            << Swet << ","
            // wave height
            << wave_z << ","
            // thrust per propeller + sum
            << T[0] << "," << T[1] << "," << T[2] << "," << T[3] << "," << T_sum << ","
            // RPM per propeller
            << RPM[0] << "," << RPM[1] << "," << RPM[2] << "," << RPM[3] << ","
            // raw air-model RPM per propeller
            << airRPM[0] << "," << airRPM[1] << "," << airRPM[2] << "," << airRPM[3] << ","
            // calibrated air electrical observables
            << airCurrent[0] << "," << airCurrent[1] << "," << airCurrent[2] << "," << airCurrent[3] << ","
            << airPower[0] << "," << airPower[1] << "," << airPower[2] << "," << airPower[3] << ","
            // hybrid coefficients
            << rho_eff[0] << "," << rho_eff[1] << "," << rho_eff[2] << "," << rho_eff[3] << ","
            << rho_ratio[0] << "," << rho_ratio[1] << "," << rho_ratio[2] << "," << rho_ratio[3] << ","
            << eff_ratio[0] << "," << eff_ratio[1] << "," << eff_ratio[2] << "," << eff_ratio[3] << ","
            << raw_T[0] << "," << raw_T[1] << "," << raw_T[2] << "," << raw_T[3] << ","
            << water_T[0] << "," << water_T[1] << "," << water_T[2] << "," << water_T[3] << ","
            << air_T[0] << "," << air_T[1] << "," << air_T[2] << "," << air_T[3] << ","
            // metadata
            << "stonefish_native"
            << ",0"
            << ",stonefish_pid"
            << "," << commandedTargetAlt_
            << "," << command
            << "," << domainState
            << "," << eventLabel
            << "," << propSubmergedRatio
            << ",stonefish_pid"
            // notes (debug info)
            << ",throttle=" << throttle
            << "; target_rate=" << targetAltRate_
            << "; final_z_ref=" << targetAlt_
            << "; des_roll=" << desRoll
            << "; des_pitch=" << desPitch
            << "; roll_out=" << rollOut
            << "; pitch_out=" << pitchOut
            << "; yaw_out=" << yawOut
            << "; mission_state=" << getMissionStateName();
    csvLog_ << "\n";
}

void Teleh4zZAxisCrossDomainTestManager::BuildScenario()
{
    simulationTime_ = 0.0;
    stepCounter_ = 0;
    missionTimer_ = 0.0;
    missionState_ = ZAxisMissionState::WATER_HOLD;
    targetX_ = 0.0;
    targetY_ = 0.0;
    targetAlt_ = zWater_;
    commandedTargetAlt_ = targetAlt_;
    targetYawRate_ = M_PI;
    isKilled_ = false;
    firstModeUpdate_ = true;
    lastInWater_ = false;
    lastThrottle_ = 0.0;
    lastLinearVelocity_ = sf::Vector3(0.0, 0.0, 0.0);
    lastAngularVelocity_ = sf::Vector3(0.0, 0.0, 0.0);
    resetAllPID();

    sf::Scalar erp, stopErp;
    getJointErp(erp, stopErp);
    sf::Scalar erp2 = getDynamicsWorld()->getSolverInfo().m_erp2;
    sf::Scalar globalDamping = getDynamicsWorld()->getSolverInfo().m_damping;
    sf::Scalar globalFriction = getDynamicsWorld()->getSolverInfo().m_friction;
    sf::Scalar linSleep, angSleep;
    getSleepingThresholds(linSleep, angSleep);
    globalDamping = 0.1;
    setSolverParams(erp, stopErp, erp2, globalDamping, globalFriction, linSleep, angSleep);

    sf::Scalar waveHeight = 0.3;
    if (const char* env = std::getenv("SF_WAVE_HEIGHT")) {
        waveHeight = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    unsigned int fdPrescaler = waveHeight > sf::Scalar(0.0) ? 4u : 1u;
    if (const char* env = std::getenv("SF_FD_PRESCALER")) {
        fdPrescaler = std::max(1, std::stoi(env));
    }
    setFluidDynamicsPrescaler(fdPrescaler);

    EnableOcean(waveHeight);
    getOcean()->setWaterType(0.2);
    getOcean()->EnableCurrents();
    getAtmosphere()->SetSunPosition(0.0, 60.0);
    getNED()->Init(41.77737, 3.03376, 0.0);

    sf::Scalar carbonDensity = 950.0;
    sf::Scalar plasticDensity = 950.0;
    if (const char* env = std::getenv("SF_CARBON_DENSITY")) {
        carbonDensity = std::max(sf::Scalar(1.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_PLASTIC_DENSITY")) {
        plasticDensity = std::max(sf::Scalar(1.0), sf::Scalar(std::stod(env)));
    }

    CreateMaterial("CarbonFiber", carbonDensity, 0.3);
    CreateMaterial("Plastic", plasticDensity, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Fiberglass", 1500.0, 0.4);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.3);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);
    SetMaterialsInteraction("CarbonFiber", "Ground", 0.5, 0.3);

    CreateLook("body_color", sf::Color::RGB(0.15f, 0.15f, 0.15f), 0.4f, 0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f, 0.9f, 0.2f), 0.5f, 0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f, 0.2f, 0.2f), 0.3f, 0.5f);
    CreateLook("propeller_red", sf::Color::RGB(0.6f, 0.1f, 0.1f), 0.3f, 0.3f);
    CreateLook("propeller_blue", sf::Color::RGB(0.1f, 0.2f, 0.6f), 0.3f, 0.3f);
    CreateLook("ground_color", sf::Color::RGB(0.4f, 0.35f, 0.3f), 0.8f, 0.0f);

    sf::Plane* seabed = new sf::Plane("Seabed", 100.0, "Ground", "ground_color");
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0, 0, 10.0)));

    sf::BodyPhysicsSettings bodyPhy;
    bodyPhy.mode = sf::BodyPhysicsMode::FLOATING;
    bodyPhy.collisions = true;
    bodyPhy.buoyancy = true;

    sf::BodyPhysicsSettings armPhy = bodyPhy;

    const bool hasGraphics = sf::SimulationApp::getApp() && sf::SimulationApp::getApp()->hasGraphics();
    const std::string dataPath = sf::GetDataPath();
    auto makePolyhedron = [&](const std::string& name,
                              const sf::BodyPhysicsSettings& settings,
                              const std::string& mesh,
                              const std::string& material,
                              const std::string& look) {
        if (hasGraphics) {
            return new sf::Polyhedron(name, settings, mesh, sf::Scalar(1.0), sf::I4(),
                                      mesh, sf::Scalar(1.0), sf::I4(), material, look);
        }
        return new sf::Polyhedron(name, settings, mesh, sf::Scalar(1.0), sf::I4(), material, look);
    };

    sf::Polyhedron* bodyMain = makePolyhedron("body_main", bodyPhy, dataPath + "teleh4z_body.obj",
                                              "CarbonFiber", "body_color");
    sf::Polyhedron* buoyancyShell = makePolyhedron("buoyancy_shell", bodyPhy,
                                                   dataPath + "teleh4z_buoyancy_shell.obj",
                                                   "Plastic", "buoyancy_shell");

    baseLink_ = new sf::Compound("base_link", bodyPhy, bodyMain, sf::I4());
    baseLink_->AddExternalPart(buoyancyShell, sf::I4());

    sf::Polyhedron* armLeft = makePolyhedron("arm_left_link", armPhy, dataPath + "teleh4z_arm_left.obj",
                                             "CarbonFiber", "arm_color");
    sf::Polyhedron* armRight = makePolyhedron("arm_right_link", armPhy, dataPath + "teleh4z_arm_right.obj",
                                              "CarbonFiber", "arm_color");

    std::vector<sf::SolidEntity*> otherLinks{armLeft, armRight};
    robot_ = new sf::FeatherstoneRobot("teleh4z", false);
    robot_->DefineLinks(baseLink_, otherLinks, false);

    sf::Quaternion leftArmRot(sf::Vector3(1.0, 0.0, 0.0), M_PI_2);
    robot_->DefineFixedJoint(
        "arm_left_fixed_joint", "base_link", "arm_left_link",
        sf::Transform(leftArmRot, sf::Vector3(0.0219, 0.0445, 0.0705))
    );
    sf::Quaternion rightArmRot(sf::Vector3(-1.0, 0.0, 0.0), M_PI_2);
    robot_->DefineFixedJoint(
        "arm_right_fixed_joint", "base_link", "arm_right_link",
        sf::Transform(rightArmRot, sf::Vector3(0.0219, -0.0445, 0.0705))
    );
    robot_->BuildKinematicStructure();
    std::cout << "Teleh4z arms fixed at deployed angle." << std::endl;

    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SURFACE;
    propPhy.collisions = false;
    propPhy.buoyancy = false;

    const sf::Scalar propellerMeshScale = PROPELLER_DIAMETER / sf::Scalar(0.2);
    auto propellerMesh1 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftfront", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_red");
    auto propellerMesh2 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftback", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_blue");
    auto propellerMesh3 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightfront", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_blue");
    auto propellerMesh4 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightback", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_red");

    constexpr sf::Scalar kWaterRotorTau = 0.01875;
    auto rotorModel1 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto rotorModel2 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto rotorModel3 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto rotorModel4 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto thrustModel1 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    auto thrustModel2 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    auto thrustModel3 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    auto thrustModel4 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    const auto airCalibration = MakeTeleh4zAirPropellerCalibration();

    props_.resize(4, nullptr);
    constexpr bool kFaceDownForceDirection = false;
    props_[0] = new sf::HybridPropellerManager("HybridProp1", propellerMesh1, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel1, thrustModel1, maxSetpointWater_, true, false, true,
        kFaceDownForceDirection, airCalibration);
    props_[1] = new sf::HybridPropellerManager("HybridProp2", propellerMesh2, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel2, thrustModel2, maxSetpointWater_, false, false, true,
        kFaceDownForceDirection, airCalibration);
    props_[2] = new sf::HybridPropellerManager("HybridProp3", propellerMesh3, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel3, thrustModel3, maxSetpointWater_, false, false, true,
        kFaceDownForceDirection, airCalibration);
    props_[3] = new sf::HybridPropellerManager("HybridProp4", propellerMesh4, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel4, thrustModel4, maxSetpointWater_, true, false, true,
        kFaceDownForceDirection, airCalibration);

    sf::Quaternion propRotLeft(-M_PI_2, 0, 0);
    sf::Quaternion propRotRight(M_PI_2, 0, 0);
    robot_->AddLinkActuator(props_[0], "arm_left_link",
        sf::Transform(propRotLeft, sf::Vector3(0.078168, -0.01, -0.084774)));
    robot_->AddLinkActuator(props_[1], "arm_left_link",
        sf::Transform(propRotLeft, sf::Vector3(-0.113577, -0.01, -0.084774)));
    robot_->AddLinkActuator(props_[2], "arm_right_link",
        sf::Transform(propRotRight, sf::Vector3(0.078168, 0.01, -0.084774)));
    robot_->AddLinkActuator(props_[3], "arm_right_link",
        sf::Transform(propRotRight, sf::Vector3(-0.113577, 0.01, -0.084774)));

    for (auto* prop : props_) {
        if (prop) prop->setSetpoint(0.0);
    }

    initCsvLog();

    imu_ = new sf::IMU("imu");
    robot_->AddLinkSensor(imu_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));

    AddRobot(robot_, sf::Transform(sf::Quaternion(0.0, M_PI, 0.0), sf::Vector3(0.0, 0.0, zWater_)));

    SolveICProblem();

    std::cout << "Teleh4z Z-axis cross-domain scenario built. "
              << "z_water=" << zWater_ << " z_air=" << zAir_
              << " targetRate=" << targetAltRate_
              << " waveHeight=" << waveHeight
              << " fdPrescaler=" << fdPrescaler
              << " maxSetpointAir=" << maxSetpointAir_
              << " maxSetpointWater=" << maxSetpointWater_;
    if (debugSinglePropEnabled_) {
        std::cout << " debugPropIndex=" << debugPropIndex_
                  << " debugPropSetpoint=" << debugPropSetpoint_;
    }
    std::cout << std::endl;
}

void Teleh4zZAxisCrossDomainTestManager::updateMission(sf::Scalar dt)
{
    missionTimer_ += dt;
    switch (missionState_) {
        case ZAxisMissionState::WATER_HOLD:
            targetX_ = 0.0;
            targetY_ = 0.0;
            targetAlt_ = zWater_;
            commandedTargetAlt_ = targetAlt_;
            if (missionTimer_ >= waterHoldDuration_) {
                missionTimer_ = 0.0;
                missionState_ = ZAxisMissionState::ASCEND;
                targetAlt_ = zAir_;
                resetAllPID();
            }
            break;
        case ZAxisMissionState::ASCEND:
            targetX_ = 0.0;
            targetY_ = 0.0;
            targetAlt_ = zAir_;
            {
                const sf::Scalar maxStep = targetAltRate_ * std::max(dt, sf::Scalar(0.0));
                const sf::Scalar delta = targetAlt_ - commandedTargetAlt_;
                if (std::abs(delta) <= maxStep) {
                    commandedTargetAlt_ = targetAlt_;
                } else {
                    commandedTargetAlt_ += (delta > sf::Scalar(0.0) ? maxStep : -maxStep);
                }
            }
            if (getRobotPose().getOrigin().z() <= zAir_ + sf::Scalar(0.10)) {
                const sf::Vector3 airHoverPos = getRobotPose().getOrigin();
                targetX_ = airHoverPos.x();
                targetY_ = airHoverPos.y();
                missionTimer_ = 0.0;
                missionState_ = ZAxisMissionState::AIR_HOVER;
            }
            break;
        case ZAxisMissionState::AIR_HOVER:
            targetAlt_ = zAir_;
            {
                const sf::Scalar maxStep = targetAltRate_ * std::max(dt, sf::Scalar(0.0));
                const sf::Scalar delta = targetAlt_ - commandedTargetAlt_;
                if (std::abs(delta) <= maxStep) {
                    commandedTargetAlt_ = targetAlt_;
                } else {
                    commandedTargetAlt_ += (delta > sf::Scalar(0.0) ? maxStep : -maxStep);
                }
            }
            break;
    }
}

void Teleh4zZAxisCrossDomainTestManager::lockRobotXY(sf::Transform& pose, sf::Vector3& linearVel)
{
    if (!robot_) return;

    sf::Vector3 lockedOrigin = pose.getOrigin();
    lockedOrigin.setX(sf::Scalar(0.0));
    lockedOrigin.setY(sf::Scalar(0.0));

    if (lockedOrigin.distance2(pose.getOrigin()) > sf::Scalar(1e-12))
    {
        pose.setOrigin(lockedOrigin);
        if (sf::FeatherstoneEntity* dynamics = robot_->getDynamics()) {
            if (btMultiBody* multiBody = dynamics->getMultiBody()) {
                sf::Transform baseTransform = pose * baseLink_->getCG2CTransform().inverse();
                multiBody->setBaseWorldTransform(baseTransform);
                if (multiBody->getBaseCollider()) {
                    multiBody->getBaseCollider()->setWorldTransform(baseTransform);
                }
            }
        }
    }

    linearVel.setX(sf::Scalar(0.0));
    linearVel.setY(sf::Scalar(0.0));
    if (sf::FeatherstoneEntity* dynamics = robot_->getDynamics()) {
        if (btMultiBody* multiBody = dynamics->getMultiBody()) {
            btVector3 baseVel = multiBody->getBaseVel();
            baseVel.setX(0.0);
            baseVel.setY(0.0);
            multiBody->setBaseVel(baseVel);
        }
    }
}

void Teleh4zZAxisCrossDomainTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if (!robot_) return;
    simulationTime_ += dt;

    if (autoTestEnabled_ && simulationTime_ >= autoTestDuration_) {
        std::cout << "[AUTOTEST] Completed at t=" << simulationTime_ << "s" << std::endl;
        closeCsvLog();
        StopSimulation();
        std::exit(0);
        return;
    }

    sf::SolidEntity* mainBody = static_cast<sf::SolidEntity*>(getEntity("base_link"));
    if (!mainBody) mainBody = baseLink_;
    if (!mainBody) return;

    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    sf::Vector3 euler = modelEulerToRobotEuler(quatToEuler(pose.getRotation()));
    sf::Vector3 linearVel = mainBody->getLinearVelocity();
    sf::Vector3 angularVel = mainBody->getAngularVelocity();

    if (sf::FeatherstoneEntity* dynamics = robot_->getDynamics()) {
        if (btMultiBody* multiBody = dynamics->getMultiBody()) {
            btVector3 baseVel = multiBody->getBaseVel();
            linearVel = sf::Vector3(baseVel.x(), baseVel.y(), baseVel.z());
            btVector3 omega = multiBody->getBaseOmega();
            angularVel = sf::Vector3(omega.x(), omega.y(), omega.z());
        }
    }
    lockRobotXY(pose, linearVel);
    pos = pose.getOrigin();

    updateMission(dt);

    if (isKilled_) {
        applyMix(0, 0, 0, 0);
        return;
    }

    sf::Vector3 bodyZ = pose.getBasis().getColumn(2);
    sf::Scalar verticalAlignment = clampScalar(std::abs(bodyZ.z()), sf::Scalar(0.0), sf::Scalar(1.0));
    sf::Scalar tiltAngle = std::acos(verticalAlignment);
    if (simulationTime_ > sf::Scalar(0.5) && tiltAngle > sf::Scalar(80.0 * M_PI / 180.0)) {
        isKilled_ = true;
        applyMix(0, 0, 0, 0);
        std::cout << "[CTRL] Tilt protection. roll=" << euler.x()
                  << " pitch=" << euler.y()
                  << " tilt=" << tiltAngle * 180.0 / M_PI << " deg" << std::endl;
        return;
    }

    if (debugSinglePropEnabled_) {
        applyDebugSingleProp();
        if (stepCounter_ % 50 == 0) {
            logDebugSingleProp(pos, euler);
        }
        ++stepCounter_;
        return;
    }

    sf::Scalar propSubmergedRatio = 0.0;
    int propCount = 0;
    for (auto* prop : props_) {
        if (!prop) continue;
        propSubmergedRatio += prop->getCurrentInWater() ? sf::Scalar(1.0) : sf::Scalar(0.0);
        ++propCount;
    }
    if (propCount > 0) propSubmergedRatio /= sf::Scalar(propCount);
    const bool inWater = propSubmergedRatio >= sf::Scalar(1.0);

    if (firstModeUpdate_ || inWater != lastInWater_) {
        if (inWater) {
            std::cout << "[MODE] WATER propRatio=" << propSubmergedRatio << std::endl;
            setWaterPIDParams();
        } else {
            std::cout << "[MODE] AIR propRatio=" << propSubmergedRatio << std::endl;
            setAirPIDParams();
        }
        resetAllPID();
        lastInWater_ = inWater;
        firstModeUpdate_ = false;
    }

    sf::Scalar altErr = clampScalar(pos.z() - commandedTargetAlt_, sf::Scalar(-1.0), sf::Scalar(1.0));
    sf::Scalar altOut = pidAlt_.step(altErr, dt);
    const sf::Scalar altIntegLimit = inWater ? sf::Scalar(0.15) : sf::Scalar(0.45);
    pidAlt_.integ = clampScalar(pidAlt_.integ, -altIntegLimit, altIntegLimit);

    sf::Scalar throttle = -altOut;
    sf::Scalar dynamicThrottleMax = inWater
        ? waterThrottleLimit_
        : sf::Scalar(1.0) + sf::Scalar(5.0) * propSubmergedRatio;
    throttle = clampScalar(throttle, -dynamicThrottleMax, dynamicThrottleMax);
    lastThrottle_ = throttle;

    sf::Scalar xErr = targetX_ - pos.x();
    sf::Scalar yErr = targetY_ - pos.y();
    sf::Scalar desPitch = targetPitch_;
    sf::Scalar desRoll = targetRoll_;
    if (missionState_ == ZAxisMissionState::WATER_HOLD) {
        sf::Scalar xCmd = pidPosX_.step(xErr, dt);
        sf::Scalar yCmd = pidPosY_.step(yErr, dt);
        const sf::Scalar posIntegLimit = sf::Scalar(0.3);
        const sf::Scalar desTiltLimit = sf::Scalar(0.4);
        pidPosX_.integ = clampScalar(pidPosX_.integ, -posIntegLimit, posIntegLimit);
        pidPosY_.integ = clampScalar(pidPosY_.integ, -posIntegLimit, posIntegLimit);
        xCmd = clampScalar(xCmd, -desTiltLimit, desTiltLimit);
        yCmd = clampScalar(yCmd, -desTiltLimit, desTiltLimit);

        const sf::Scalar cosYaw = std::cos(euler.z());
        const sf::Scalar sinYaw = std::sin(euler.z());
        desPitch = xCmd * cosYaw - yCmd * sinYaw;
        desRoll = xCmd * sinYaw - yCmd * cosYaw;
        desPitch = clampScalar(desPitch, -desTiltLimit, desTiltLimit);
        desRoll = clampScalar(desRoll, -desTiltLimit, desTiltLimit);
    } else if (missionState_ == ZAxisMissionState::AIR_HOVER) {
        const sf::Scalar kAirPos = 0.05;
        const sf::Scalar kAirVel = 0.08;
        const sf::Scalar desTiltLimit = 0.05;
        sf::Scalar xCmd = kAirPos * xErr - kAirVel * linearVel.x();
        sf::Scalar yCmd = kAirPos * yErr - kAirVel * linearVel.y();
        xCmd = clampScalar(xCmd, -desTiltLimit, desTiltLimit);
        yCmd = clampScalar(yCmd, -desTiltLimit, desTiltLimit);

        const sf::Scalar cosYaw = std::cos(euler.z());
        const sf::Scalar sinYaw = std::sin(euler.z());
        desPitch = -(xCmd * cosYaw - yCmd * sinYaw);
        desRoll = -(xCmd * sinYaw - yCmd * cosYaw);
        desPitch = clampScalar(desPitch, -desTiltLimit, desTiltLimit);
        desRoll = clampScalar(desRoll, -desTiltLimit, desTiltLimit);

        pidPosX_.reset();
        pidPosY_.reset();
    } else {
        pidPosX_.reset();
        pidPosY_.reset();
    }

    sf::Scalar rollErr = desRoll - euler.x();
    sf::Scalar pitchErr = euler.y() - desPitch;
    sf::Scalar yawErr = wrapPi(targetYawRate_ - euler.z());

    sf::Scalar rollOut = pidRoll_.step(rollErr, dt);
    sf::Scalar pitchOut = pidPitch_.step(pitchErr, dt);
    sf::Scalar yawOut = pidYawRate_.step(yawErr, dt);

    rollOut = -rollOut;
    pitchOut = -pitchOut;
    yawOut = -yawOut;

    rollOut = clampScalar(rollOut, sf::Scalar(-0.35), sf::Scalar(0.35));
    pitchOut = clampScalar(pitchOut, sf::Scalar(-0.25), sf::Scalar(0.25));
    yawOut = clampScalar(yawOut, sf::Scalar(-0.15), sf::Scalar(0.15));
    if (missionState_ != ZAxisMissionState::WATER_HOLD) {
        yawOut = 0.0;
        pidYawRate_.reset();
    }

    applyMix(throttle, rollOut, pitchOut, yawOut);

    sf::Scalar totalThrust = 0.0;
    sf::Vector3 totalForce(0.0, 0.0, 0.0);
    for (auto* prop : props_) {
        if (!prop) continue;
        totalThrust += prop->getThrust();
        totalForce += prop->getWorldForceAxis() * prop->getThrust();
    }

    logCsvRow(dt, pos, euler, linearVel, angularVel, throttle, desRoll, desPitch,
              rollOut, pitchOut, yawOut, propSubmergedRatio);

    if (stepCounter_ % 100 == 0) {
        std::cout << "[Step " << stepCounter_ << "] state=" << getMissionStateName()
                  << " pos=(" << pos.x() << ", " << pos.y() << ", " << pos.z() << ")"
                  << " target=(" << targetX_ << ", " << targetY_ << ", " << commandedTargetAlt_ << ")"
                  << " finalZ=" << targetAlt_
                  << " rpy=(" << euler.x() << ", " << euler.y() << ", " << euler.z() << ")"
                  << " throttle=" << throttle
                  << " desRP=(" << desRoll << ", " << desPitch << ")"
                  << " ctrl=(" << rollOut << ", " << pitchOut << ", " << yawOut << ")"
                  << " propRatio=" << propSubmergedRatio
                  << " thrust=" << totalThrust
                  << " force=(" << totalForce.x() << ", " << totalForce.y() << ", " << totalForce.z() << ")"
                  << " props=";
        for (size_t i = 0; i < props_.size(); ++i) {
            const auto* prop = props_[i];
            if (!prop) continue;
            std::cout << "p" << i << "{sp=" << prop->getSetpoint()
                      << ",om=" << prop->getOmega()
                      << ",T=" << prop->getThrust() << "}";
        }
        std::cout << std::endl;
    }

    ++stepCounter_;
}

sf::Transform Teleh4zZAxisCrossDomainTestManager::getRobotPose() const
{
    return robot_ ? robot_->getTransform() : sf::I4();
}

sf::Vector3 Teleh4zZAxisCrossDomainTestManager::getRobotEuler() const
{
    return robot_ ? modelEulerToRobotEuler(quatToEuler(robot_->getTransform().getRotation())) : sf::Vector3(0, 0, 0);
}

sf::Vector3 Teleh4zZAxisCrossDomainTestManager::getRobotLinearVelocity() const
{
    return lastLinearVelocity_;
}

const char* Teleh4zZAxisCrossDomainTestManager::getMissionStateName() const
{
    switch (missionState_) {
        case ZAxisMissionState::WATER_HOLD: return "WATER_HOLD";
        case ZAxisMissionState::ASCEND: return "ASCEND";
        case ZAxisMissionState::AIR_HOVER: return "AIR_HOVER";
    }
    return "UNKNOWN";
}
