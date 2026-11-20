/*
    Teleh4zTestManager.cpp
    Stonefish test manager implementation for Teleh4z water-air cross-domain robot.
*/

#include "Teleh4zTestManager.h"

#include <entities/solids/Polyhedron.h>
#include <entities/solids/Compound.h>
#include <entities/solids/Box.h>
#include <core/FeatherstoneRobot.h>
#include <core/ScenarioParser.h>
#include <utils/SystemUtil.hpp>
#include <utils/UnitSystem.h>
#include <entities/statics/Plane.h>
#include <entities/forcefields/Uniform.h>
#include <iostream>
#include <cmath>

Teleh4zTestManager::Teleh4zTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE)
    , baseLink_(nullptr)
    , robot_(nullptr)
    , armLeftServo_(nullptr)
    , armRightServo_(nullptr)
    , imu_(nullptr)
    , pressure_(nullptr)
    , dvl_(nullptr)
    , inWater_(false)
    , stepCounter_(0)
{
}

Teleh4zTestManager::~Teleh4zTestManager()
{
}

sf::Vector3 Teleh4zTestManager::quatToEuler(const sf::Quaternion& q)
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

void Teleh4zTestManager::BuildScenario()
{
    std::cout << "========================================" << std::endl;
    std::cout << "Building Teleh4z Test Scenario" << std::endl;
    std::cout << "========================================" << std::endl;

    // ====== Materials ======
    CreateMaterial("CarbonFiber", 800.0, 0.3);
    CreateMaterial("Plastic", 500.0, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Neutral", 1000.0, 0.5);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Aluminium", "Aluminium", 0.4, 0.2);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);

    // ====== Looks ======
    CreateLook("body_color", sf::Color::RGB(0.15f, 0.15f, 0.15f), 0.4f, 0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f, 0.9f, 0.2f), 0.5f, 0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f, 0.2f, 0.2f), 0.3f, 0.5f);
    CreateLook("propeller_water", sf::Color::RGB(0.1f, 0.1f, 0.1f), 0.2f, 0.8f);
    CreateLook("propeller_air_red", sf::Color::RGB(0.6f, 0.1f, 0.1f), 0.3f, 0.3f);
    CreateLook("propeller_air_blue", sf::Color::RGB(0.1f, 0.2f, 0.6f), 0.3f, 0.3f);

    // ====== Environment ======
    // Enable ocean with waves (wave height 0.0 = no waves for testing)
    EnableOcean(0.3);  // 先禁用波浪测试
    getOcean()->setWaterType(0.25);

    // Set sun position
    getAtmosphere()->SetSunPosition(0.0, 60.0);

    // Initialize NED coordinate system
    getNED()->Init(41.77737, 3.03376, 0.0);

    // Add seabed
    sf::Plane* seabed = new sf::Plane("Seabed", 100.0, "Ground", "body_color");
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0, 0, 10.0)));

    // ====== Build Robot Manually (not from scenario file) ======
    std::cout << "Building robot manually..." << std::endl;

    // 设置物理模式 - 类似 FluidDynamicsTestManager 的方式
    sf::BodyPhysicsSettings phy;
    phy.mode = sf::BodyPhysicsMode::FLOATING;  // 使用 FLOATING 模式，支持跨介质
    phy.collisions = true;
    phy.buoyancy = true;

    // 创建机身主体
    sf::Polyhedron* bodyMain = new sf::Polyhedron(
        "body_main", phy,
        sf::GetDataPath() + "teleh4z_body.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "body_color"
    );

    // 创建浮力外壳
    sf::Polyhedron* buoyancyShell = new sf::Polyhedron(
        "buoyancy_shell", phy,
        sf::GetDataPath() + "teleh4z_buoyancy_shell.obj",
        sf::Scalar(1.0), sf::I4(),
        "Plastic", "buoyancy_shell"
    );

    // 创建 Compound 作为 base_link
    sf::Compound* baseLink = new sf::Compound("base_link", phy, bodyMain, sf::I4());
    baseLink->AddExternalPart(buoyancyShell, sf::I4());

    // 创建手臂
    sf::Polyhedron* armLeft = new sf::Polyhedron(
        "arm_left_link", phy,
        sf::GetDataPath() + "teleh4z_arm_left.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "arm_color"
    );

    sf::Polyhedron* armRight = new sf::Polyhedron(
        "arm_right_link", phy,
        sf::GetDataPath() + "teleh4z_arm_right.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "arm_color"
    );

    // 收集其他 links (不包含 base link)
    std::vector<sf::SolidEntity*> otherLinks;
    otherLinks.push_back(armLeft);
    otherLinks.push_back(armRight);

    // 创建机器人
    robot_ = new sf::FeatherstoneRobot("teleh4z", false);

    // 定义 links: baseLink 是基座，otherLinks 是其他链接
    robot_->DefineLinks(baseLink, otherLinks, false);

    // 定义关节 - 左臂关节
    robot_->DefineRevoluteJoint(
        "arm_left_joint",
        "base_link", "arm_left_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, 0.0445, 0.0705)),
        sf::Vector3(1.0, 0.0, 0.0),  // 轴沿 X 轴
        std::make_pair(0.0, 1.5708)   // 0-90度
    );

    // 定义关节 - 右臂关节
    robot_->DefineRevoluteJoint(
        "arm_right_joint",
        "base_link", "arm_right_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, -0.0445, 0.0705)),
        sf::Vector3(-1.0, 0.0, 0.0),  // 轴沿 -X 轴
        std::make_pair(0.0, 1.5708)   // 0-90度
    );

    // 构建运动学结构
    robot_->BuildKinematicStructure();

    // 创建并添加伺服电机 - 降低增益防止剧烈反应
    // Servo 参数: position_gain, velocity_gain, max_torque
    // 机器人质量约 0.955kg，扭矩不宜过大
    armLeftServo_ = new sf::Servo("arm_left_servo", 0.5, 0.5, 10.0);
    armRightServo_ = new sf::Servo("arm_right_servo", 0.5, 0.5, 10.0);

    robot_->AddJointActuator(armLeftServo_, "arm_left_joint");
    robot_->AddJointActuator(armRightServo_, "arm_right_joint");

    // 设置初始手臂角度（在 SolveICProblem 之前）
    const sf::Scalar ARM_ANGLE_90_DEG = 0;  // 90 degrees in radians 1.5708
    armLeftServo_->setDesiredPosition(ARM_ANGLE_90_DEG);
    armRightServo_->setDesiredPosition(ARM_ANGLE_90_DEG);
    std::cout << "Arm servos initialized to 90 degrees (" << ARM_ANGLE_90_DEG << " rad)" << std::endl;

    // 创建传感器
    imu_ = new sf::IMU("imu");
    pressure_ = new sf::Pressure("pressure");
    dvl_ = new sf::DVL("dvl", 30.0, false);

    // 添加传感器到机器人
    robot_->AddLinkSensor(imu_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));
    robot_->AddLinkSensor(pressure_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));
    robot_->AddLinkSensor(dvl_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));

    // 添加机器人到仿真
    // 注意：Stonefish 中 z > 0 表示水下，z < 0 表示空中
    // 初始位置设在空中 (z = -0.5)，让机器人落入水中
    AddRobot(robot_, sf::Transform(sf::Quaternion(0.0, 0.0, M_PI), sf::Vector3(0.0, 0.0, 0.0)));

    // ====== Initial Conditions ======
    std::cout << "Solving initial conditions..." << std::endl;
    SolveICProblem();

    // 打印物理模式确认
    std::cout << "[BuildScenario] base_link phy.mode = "
              << (int)baseLink->getBodyPhysicsMode() << std::endl;

    std::cout << "========================================" << std::endl;
    std::cout << "Scenario build complete!" << std::endl;
    std::cout << "========================================" << std::endl;
}

void Teleh4zTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if (!robot_) return;

    // Get robot state
    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    sf::Quaternion q = pose.getRotation();
    sf::Vector3 euler = quatToEuler(q);

    // Check if in water
    updateEnvironmentDetection();

    // Print status periodically
    if (stepCounter_ % 100 == 0) {
        std::cout << "[Step " << stepCounter_ << "] "
                  << "Pos: (" << pos.x() << ", " << pos.y() << ", " << pos.z() << ") "
                  << "RPY: (" << euler.x() << ", " << euler.y() << ", " << euler.z() << ") "
                  << "Mode: " << (inWater_ ? "WATER" : "AIR") << std::endl;
    }

    stepCounter_++;
}

void Teleh4zTestManager::setArmAngle(bool leftArm, sf::Scalar angle)
{
    // Clamp angle to valid range [0, 90 degrees]
    angle = std::max(sf::Scalar(0.0), std::min(sf::Scalar(1.5708), angle));

    if (leftArm && armLeftServo_) {
        armLeftServo_->setDesiredPosition(angle);
    } else if (!leftArm && armRightServo_) {
        armRightServo_->setDesiredPosition(angle);
    }
}

void Teleh4zTestManager::setWaterPropeller(int index, sf::Scalar setpoint)
{
    if (index >= 0 && index < 4 && waterProps_[index]) {
        waterProps_[index]->setSetpoint(setpoint);
    }
}

void Teleh4zTestManager::setAirPropeller(int index, sf::Scalar setpoint)
{
    if (index >= 0 && index < 4 && airProps_[index]) {
        airProps_[index]->setSetpoint(setpoint);
    }
}

sf::Transform Teleh4zTestManager::getRobotPose() const
{
    if (robot_) {
        return robot_->getTransform();
    }
    return sf::Transform::getIdentity();
}

bool Teleh4zTestManager::isInWater() const
{
    return inWater_;
}

void Teleh4zTestManager::updateEnvironmentDetection()
{
    if (!robot_) return;

    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();

    // In Stonefish: z > 0 means underwater (below surface), z < 0 means in air (above surface)
    // GetDepth() returns point.z, and GetDepth() >= 0 means underwater
    inWater_ = (pos.z() > 0.0);
}