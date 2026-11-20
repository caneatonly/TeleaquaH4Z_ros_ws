#include "FluidDynamicsTestManager.h"
#include <entities/solids/Box.h>
#include <entities/solids/Compound.h> 
#include <actuators/HybridPropellerManager.h>
#include <actuators/ActuatorDynamics.h>
#include <sensors/scalar/Odometry.h>
#include <core/FeatherstoneRobot.h>
#include <graphics/OpenGLTrackball.h>
#include <utils/SystemUtil.hpp>
#include <utils/UnitSystem.h>
#include <core/NED.h>
#include <btBulletDynamicsCommon.h> 
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <sstream>
#include <algorithm>
#include <entities/solids/Polyhedron.h>
#include <entities/forcefields/Jet.h>
#include <entities/forcefields/Uniform.h>
#include <entities/statics/Plane.h>
#include <entities/statics/Obstacle.h>
#include <entities/solids/Torus.h> 

// 将 FlyingTestManager 中的欧拉角转换函数拷贝过来
sf::Vector3 FluidDynamicsTestManager::quatToEuler(const sf::Quaternion& q)
{
    sf::Scalar ysqr = q.y()*q.y();
    sf::Scalar t0 = 2*(q.w()*q.x() + q.y()*q.z());
    sf::Scalar t1 = 1 - 2*(q.x()*q.x() + ysqr);
    sf::Scalar roll = std::atan2(t0, t1);
    sf::Scalar t2 = 2*(q.w()*q.y() - q.z()*q.x());
    t2 = std::max(sf::Scalar(-1), std::min(sf::Scalar(1), t2));
    sf::Scalar pitch = std::asin(t2);
    sf::Scalar t3 = 2*(q.w()*q.z() + q.x()*q.y());
    sf::Scalar t4 = 1 - 2*(ysqr + q.z()*q.z());
    sf::Scalar yaw = std::atan2(t3, t4);
    return sf::Vector3(roll, pitch, yaw);
}

// 与 FlyingTestManager 相同的 PID 参数
void FluidDynamicsTestManager::setAirPIDParams(){
    // Fiberglass
    pidPosX = PIDCtrl(0.4, 0.0, 0.2);
    pidPosY = PIDCtrl(0.4, 0.0, 0.2);
    pidAlt = PIDCtrl(0.5, 1.0, 0.5);
    pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.2, 0.0, 0.1);

    // WaterLike
    // pidAlt = PIDCtrl(1.0, 1.0, 1);
    // pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    // pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    // pidYawRate = PIDCtrl(0.2, 0.0, 0.1);

    // Foam
    // pidPosX = PIDCtrl(0.4, 0.0, 0.2);
    // pidPosY = PIDCtrl(0.4, 0.0, 0.2);
    // pidAlt = PIDCtrl(1.0, 0.5, 0.5);
    // pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    // pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    // pidYawRate = PIDCtrl(0.2, 0.0, 0.1);

    // Fiberglass_z2_to_z1
    // pidAlt = PIDCtrl(0.1, 0.0, 0.5);
    // pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    // pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    // pidYawRate = PIDCtrl(0.2, 0.0, 0.1);
}

void FluidDynamicsTestManager::setWaterPIDParams(){
    pidPosX = PIDCtrl(1.0, 1.0, 0.5);
    pidPosY = PIDCtrl(1.0, 1.0, 0.5);
    pidAlt = PIDCtrl(5.0, 4.5, 0.5);
    pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.2,0.0, 0.1);
}

// 新增过渡期相对保守的 PID 参数，防止姿态剧烈振荡
void FluidDynamicsTestManager::setTransitionPIDParams(){
    pidPosX = PIDCtrl(0.6, 0.0, 0.3);
    pidPosY = PIDCtrl(0.6, 0.0, 0.3);
    pidAlt = PIDCtrl(0.5, 1.0, 0.5);
    pidRoll = PIDCtrl(0.15, 0.0, 0.1);
    pidPitch = PIDCtrl(0.15, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.15, 0.0, 0.1);
}

void FluidDynamicsTestManager::applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd)
{
    sf::Scalar kRoll  = 0.2;
    sf::Scalar kPitch = 0.2;
    sf::Scalar kYaw   = 1.8;

    sf::Scalar thrust1 = th - kPitch*pitchCmd - kYaw*yawCmd; // Front
    sf::Scalar thrust2 = th + kPitch*pitchCmd - kYaw*yawCmd; // Back
    sf::Scalar thrust3 = th + kRoll*rollCmd   + kYaw*yawCmd; // Right
    sf::Scalar thrust4 = th - kRoll*rollCmd   + kYaw*yawCmd; // Left

    auto clamp = [&](sf::Scalar v) {
        if(v > maxSp) v = maxSp;
        if(v < minSp) v = minSp;
        return v;
    };

    // bool inWater = false;
    // if (thruster1_ && thruster1_->getCurrentInWater()) inWater = true;
    // else if (thruster2_ && thruster2_->getCurrentInWater()) inWater = true;
    // else if (thruster3_ && thruster3_->getCurrentInWater()) inWater = true;
    // else if (thruster4_ && thruster4_->getCurrentInWater()) inWater = true;

    // if(thruster1_) thruster1_->setSetpoint(clamp(thrust1));
    // if(thruster2_) thruster2_->setSetpoint(clamp(thrust2));
    // if(thruster3_) thruster3_->setSetpoint(clamp(thrust3));
    // if(thruster4_) thruster4_->setSetpoint(clamp(thrust4));

    // --- 新增：对最终发送给电机的控制指令进行一阶低通滤波 ---
    // alpha 控制平滑度：越小越平滑但响应越慢，1.0则无滤波 (可根据 dt 动态调整或给定固定常数)
    static sf::Scalar f_t1 = 0.0, f_t2 = 0.0, f_t3 = 0.0, f_t4 = 0.0;
    const sf::Scalar alpha = 1; 

    // 暂时取消滤波：
    // f_t1 = alpha * thrust1 + (1.0 - alpha) * f_t1;
    // f_t2 = alpha * thrust2 + (1.0 - alpha) * f_t2;
    // f_t3 = alpha * thrust3 + (1.0 - alpha) * f_t3;
    // f_t4 = alpha * thrust4 + (1.0 - alpha) * f_t4;
    
    f_t1 = thrust1;
    f_t2 = thrust2;
    f_t3 = thrust3;
    f_t4 = thrust4;

    bool inWater = false;
    if (thruster1_ && thruster1_->getCurrentInWater()) inWater = true;
    else if (thruster2_ && thruster2_->getCurrentInWater()) inWater = true;
    else if (thruster3_ && thruster3_->getCurrentInWater()) inWater = true;
    else if (thruster4_ && thruster4_->getCurrentInWater()) inWater = true;

    // 将滤波后的值发送给推进器
    if(thruster1_) thruster1_->setSetpoint(clamp(f_t1));
    if(thruster2_) thruster2_->setSetpoint(clamp(f_t2));
    if(thruster3_) thruster3_->setSetpoint(clamp(f_t3));
    if(thruster4_) thruster4_->setSetpoint(clamp(f_t4));
}

FluidDynamicsTestManager::FluidDynamicsTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE), 
      node_(rclcpp::Node::make_shared("fluid_dynamics_test")), simulation_time_(0.0) {
    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", qos,
        std::bind(&FluidDynamicsTestManager::cmdCallback, this, std::placeholders::_1));
    total_force_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/total_force", 10);
    buoyancy_force_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/buoyancy_force", 10);
    linear_velocity_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/linear_velocity", 10);
    submerged_volume_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/box/submerged_volume", 10);
    position_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/position", 10);
    
    // 简化的螺旋桨状态发布器
    thruster1_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster1/state", 10);
    thruster2_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster2/state", 10);
    thruster3_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster3/state", 10);
    thruster4_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster4/state", 10);
    
    thruster1_ = nullptr;
    thruster2_ = nullptr;
    thruster3_ = nullptr;
    thruster4_ = nullptr;

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this](){
        executor_->spin();
    });

    fuselage = nullptr;
    initialized = false;
    stepCounter = 0;

    minSp = -1.0;   // 可以在水下允许 0
    maxSp = 1.0;

    // 螺旋桨物理与推力系数参数
    propRadius = 0.2;
    thrustCoeffAir = 9.0; // 空气推力系数（与maxSetpointAir适配）
    torqueCoeffAir = 0.09;    // 空气扭矩系数
    maxSetpointAir = 5000;
    maxSetpointWater = 100;

    z1 = -1.0;  //机体完全在空中
    z2 = 1.0;   //机体完全在水中
    z3 = -0.15;  //机体部分在水中，但旋翼在空中

    targetX = 0.0;
    targetY = 0.0;
    targetAlt     = z1;
    initAlt       = 0.5;  // 可自定义初始坐标(水面下，Z向下为正)
    targetRoll    = 0.0;
    targetPitch   = 0.0;
    targetYawRate = 0.0;
    centerBodyMaterial = "Fiberglass";   //Fiberglass, WaterLike, Foam

    wave_height = 1.2;  // 设置海浪高度
    if (const char* env_w = std::getenv("SF_WAVE_HEIGHT")) {
        wave_height = std::stod(env_w);
    }


    log_csv_enabled_ = true;         // 写入 CSV（限制记录时长）开关
    // log_dir_path = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log"
    //                "/OCEANS/Wind-Current/sailing_smooth"; // 日志记录地址
    //Fiberglass_z1_to_z2, Fiberglass_z2_to_z1, Fiberglass_z1_to_z3
    //WaterLike_z1_to_z2, WaterLike_z2_to_z1, WaterLike_z1_to_z3
    //Foam_z1_to_z2, Foam_z2_to_z1, Foam_z1_to_z3
    //z1_to_z2 5.0s
    //z1_to_z3 15.0s
    //z2_to_z1 2.0s
    //HybridPropeller_z2_z1_original
    //HybridPropeller_z2_z1_submergedRatio
    //HybridPropeller_z2_z1_submergedRatioFiltered
    //directRatio_z2_to_z1, densityRatio_z2_to_z1, logRatio_z2_to_z1
    log_file_name = "thrust_test_20260421";//robust_a315_w1.2
    if (const char* env_file = std::getenv("SF_LOG_FILE")) {
        log_file_name = env_file;
    }
    log_duration = 10.0;

    long_mission_enabled_ = false;   // 长程实验 true；单程测试 false
}

void FluidDynamicsTestManager::cmdCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
{
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    pending_setpoint_ = msg->linear.x;
}

void FluidDynamicsTestManager::BuildScenario()
{
    ///////求解器///////////
    sf::Scalar erp, stopErp;
    getJointErp(erp, stopErp);
    sf::Scalar erp2 = getDynamicsWorld()->getSolverInfo().m_erp2;
    sf::Scalar globalDamping = getDynamicsWorld()->getSolverInfo().m_damping;
    sf::Scalar globalFriction = getDynamicsWorld()->getSolverInfo().m_friction;
    sf::Scalar linSleep, angSleep;
    getSleepingThresholds(linSleep, angSleep);

    globalDamping = 0.1;
    setSolverParams(erp, stopErp, erp2, globalDamping, globalFriction, linSleep, angSleep);
    setFluidDynamicsPrescaler(1);

    // === 海洋环境设置 ===
    EnableOcean(wave_height); // 启用海洋，海平面高度为0
    getOcean()->setWaterType(0.2); // 设置水体类型
    getAtmosphere()->SetSunPosition(0.0, 60.0); // 设置太阳位置
    // getAtmosphere()->SetConditions(20.0, 101300.0, 0.5);
    // getAtmosphere()->AddVelocityField(new sf::Uniform(sf::Vector3(3.0, 0.0, 0.0)));

    // getOcean()->AddVelocityField(new sf::Jet(sf::Vector3(0,0,1.0), sf::VY(), 0.3, 5.0));   // 垂直向上的喷流
    
    sf::Vector3 fluidVelocity(0.0, 0.0, 0.0);
    bool hasFluid = false;
    double fluidMag = 1.0;
    if (const char* e_mag = std::getenv("SF_FLUID_VEL_MAG")) {
        fluidMag = std::stod(e_mag);
    }
    if (const char* e_dir = std::getenv("SF_FLUID_DIR")) {
        std::string dir_str(e_dir);
        std::replace(dir_str.begin(), dir_str.end(), ',', ' ');
        std::stringstream ss(dir_str);
        double vx, vy, vz;
        ss >> vx >> vy >> vz;
        fluidVelocity.setValue(vx * fluidMag, vy * fluidMag, vz * fluidMag);
        hasFluid = true;
    }
    if (hasFluid) {
        getOcean()->AddVelocityField(new sf::Uniform(fluidVelocity));
    }
    
    getOcean()->EnableCurrents();   //  启用水流
    //getNED()->Init(41.77737, 3.03376, 0.0); // 初始化NED坐标系（经纬度）

    // 1. 材料和外观
    CreateMaterial("Fiberglass", sf::UnitSystem::Density(sf::CGS, sf::MKS, 1.5), 0.3);  //玻璃纤维 > 水
    
    CreateMaterial("Foam", sf::UnitSystem::Density(sf::CGS, sf::MKS, 0.5), 0.3);        //泡沫 < 水
    CreateMaterial("WaterLike",  sf::UnitSystem::Density(sf::CGS, sf::MKS, 1.0), 0.3);  //类水材料 ~ 水
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.2);
    SetMaterialsInteraction("Fiberglass", "Ground", 0.7, 0.4);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);

    CreateLook("grid", sf::Color::Gray(1.f), 0.8f, 0.f, 0.f, sf::GetShaderPath() + "grid.png");
    CreateLook("white", sf::Color::Gray(1.f), 0.9f, 0.0f, 0.f);
    CreateLook("propeller", sf::Color::RGB(1.f, 0.f, 0.f), 0.3f, 0.f, 0.f);
    CreateLook("Green", sf::Color::RGB(0.1f, 0.8f, 0.1f), 0.5f, 0.0f);
    CreateLook("Wood", sf::Color::RGB(0.6f, 0.4f, 0.2f), 0.8f, 0.0f, 0.0f);


    // sf::Plane* floor = new sf::Plane("Floor", 10000.f, "Ground", "Grid");
    // AddStaticEntity(floor, sf::Transform(sf::IQ(), sf::Vector3(0,0.0,2.0))); // 海平面高度为0，向上法线

    if(long_mission_enabled_ == true)
    {
        // === 创建一个海洋牧场的浮动框架 ===
        // 1. 设置物理属性（浮体）
        sf::BodyPhysicsSettings ringPhy;
        ringPhy.mode = sf::BodyPhysicsMode::FLOATING;
        ringPhy.collisions = true;
        ringPhy.buoyancy = true;


        auto addSquareRing = [&](const sf::Vector3& centerPos, int id) {
            std::string ringName = "squareRing_" + std::to_string(id);
            
            sf::Box* side1 = new sf::Box(ringName + "_side1", ringPhy, sf::Vector3(2.9, 0.2, 0.2), sf::I4(), "Foam", "Wood");
            sf::Box* side2 = new sf::Box(ringName + "_side2", ringPhy, sf::Vector3(0.2, 2.9, 0.2), sf::I4(), "Foam", "Wood");
            sf::Box* side3 = new sf::Box(ringName + "_side3", ringPhy, sf::Vector3(2.9, 0.2, 0.2), sf::I4(), "Foam", "Wood");
            sf::Box* side4 = new sf::Box(ringName + "_side4", ringPhy, sf::Vector3(0.2, 2.9, 0.2), sf::I4(), "Foam", "Wood");

            sf::Compound* floatingSquareRing = new sf::Compound(ringName, ringPhy, side1, sf::Transform(sf::IQ(), sf::Vector3(0.0, 1.4, 0.0)));
            floatingSquareRing->AddExternalPart(side2, sf::Transform(sf::IQ(), sf::Vector3(1.4, 0.0, 0.0)));
            floatingSquareRing->AddExternalPart(side3, sf::Transform(sf::IQ(), sf::Vector3(0.0, -1.4, 0.0)));
            floatingSquareRing->AddExternalPart(side4, sf::Transform(sf::IQ(), sf::Vector3(-1.4, 0.0, 0.0)));
            
            AddSolidEntity(floatingSquareRing, sf::Transform(sf::IQ(), centerPos));
        };

        // 新增: 多边形构型 (N >= 5)
        auto addPolyRing = [&](int N, const sf::Vector3& centerPos, int id) {
            if (N < 5) N = 5; // 限制至少为五边形
            
            std::string ringName = "polyRing_" + std::to_string(id);
            sf::Scalar radius = 1.8;    // 框架内接圆半径
            sf::Scalar thickness = 0.2; // 边框粗细
            
            // 计算多边形的单边长度（加上厚度补偿缝隙）
            sf::Scalar sideLength = 2.0 * radius * std::tan(M_PI / N) + thickness * 1.0; 

            if(N == 5) {
                radius = 1.4; 
                sideLength = 2.0 * radius * std::tan(M_PI / N) + thickness * 1.0; // 五边形需要更紧凑一些
            }
            else if(N == 16) {
                radius = 1.4; 
                sideLength = 2.0 * radius * std::tan(M_PI / N) + thickness * 0.98;
            }
            else if(N == 24) {
                radius = 1.4; 
                sideLength = 2.0 * radius * std::tan(M_PI / N) + thickness * 0.98;
            }

            sf::Compound* floatingPolyRing = nullptr;
            for (int i = 0; i < N; ++i) { 
                sf::Scalar angle = i * 2.0 * M_PI / N;
                sf::Vector3 pos(radius * std::cos(angle), radius * std::sin(angle), 0.0);
                sf::Quaternion rot(sf::Vector3(0.0, 0.0, 1.0), angle);
                
                // X轴为长边厚度，Y轴为长边延伸方向
                sf::Box* side = new sf::Box(ringName + "_side" + std::to_string(i), ringPhy, 
                                            sf::Vector3(thickness, sideLength, thickness), 
                                            sf::I4(), "Foam", "Wood");
                
                if (i == 0) {
                    floatingPolyRing = new sf::Compound(ringName, ringPhy, side, sf::Transform(rot, pos));
                } else {
                    floatingPolyRing->AddExternalPart(side, sf::Transform(rot, pos));
                }
            }
            AddSolidEntity(floatingPolyRing, sf::Transform(sf::IQ(), centerPos));
        };

        // 进行调用，可以在这里批量放置不同边数的多边形
        //addPolyRing(5, sf::Vector3(0.0, 0.0, 0.0), 1); // 五边形
        //addPolyRing(24, sf::Vector3(5.0, 5.0, 0.0), 2);  // 二十四边形
        //addSquareRing(sf::Vector3(5.0, 0.0, 0.0), 1); // 四边形

        //addPolyRing(16, sf::Vector3(0.0, 5.0, 0.0), 3);

        //sf::Torus* circularRing = new sf::Torus("farmRing", ringPhy, 2.0, 0.2, sf::I4(), "Foam", "Wood");
        //AddSolidEntity(circularRing, sf::Transform(sf::IQ(), sf::Vector3(0.0, 0.0, 0.0)));
        // sf::Polyhedron* circularRing = new sf::Polyhedron("farmRing", ringPhy, sf::GetDataPath() + "test2.obj", 0.001, sf::I4(), "Foam", "Wood");
        // AddSolidEntity(circularRing, sf::Transform(sf::IQ(), sf::Vector3(0.0, 0.0, 0.0)));
    }
    
    // 3. 机身和螺旋桨
    sf::BodyPhysicsSettings phy;
    phy.mode = sf::BodyPhysicsMode::FLOATING;
    phy.collisions = true;
    phy.buoyancy = true;

    sf::Box* arm1 = new sf::Box("Arm1", phy, sf::Vector3(1.0,0.01,0.01), sf::I4(), "Fiberglass", "Green");
    sf::Box* arm2 = new sf::Box("Arm2", phy, sf::Vector3(0.01,1.0,0.01), sf::I4(), "Fiberglass", "Green");
    // === 新增：中间竖直长方体机身（沿 Z 轴） ===
    sf::Box* centerBody = new sf::Box("CenterBody", phy,sf::Vector3(0.1, 0.1, 0.5), sf::I4(), centerBodyMaterial, "Green");

    sf::Compound* fuselage = new sf::Compound("Fuselage", phy, arm1, sf::I4());
    fuselage->AddExternalPart(arm2, sf::I4());
    // 把竖直长方块加在机体中心（局部坐标 (0,0,0)，无旋转）
    fuselage->AddExternalPart(centerBody, sf::I4());

    // 将无人机初始生成在 (2.5, 2.5)
    AddSolidEntity(fuselage, sf::Transform(sf::IQ(), sf::Vector3(0, 0, initAlt)));

    // 把局部变量赋给成员（如果成员同名可去掉 sf::Compound*）
    this->fuselage = fuselage;

    // 螺旋桨3D模型
    std::shared_ptr<sf::Polyhedron> propeller = std::make_shared<sf::Polyhedron>(
        "Propeller1", phy, sf::GetDataPath() + "propeller_air.obj", sf::Scalar(1), sf::I4(), "Fiberglass", "propeller");

    //auto thrustModel = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 20.0);
    auto rotorModel = std::make_shared<sf::MechanicalPI>(0.01, 8.0, 3.0, 2.0);

    // 为 4 个推进器分别创建独立的推力模型，初始密度设为空气 1.225 水 1000，后续根据当前环境自动切换
    // 注意：3号和4号推进器是反转(Left-Handed)的，RH 参数应设为 false
    auto thrustModel1 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true,  1000);
    auto thrustModel2 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true,  1000);
    auto thrustModel3 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 1000);
    auto thrustModel4 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 1000);

    // // 为 4 个推进器分别创建独立的推力模型，初始密度设为空气 1.225 水 1000，后续根据当前环境自动切换
    // // 注意：3号和4号推进器是反转(Left-Handed)的，RH 参数应设为 false
    // auto thrustModel1 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true,  1.225);
    // auto thrustModel2 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true,  1.225);
    // auto thrustModel3 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 1.225);
    // auto thrustModel4 = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 1.225);

    // 创建四个Hybrid推进器
    thruster1_ = new sf::HybridPropellerManager(
        "HybridProp1", propeller, propRadius,
        thrustCoeffAir, torqueCoeffAir, maxSetpointAir,
        rotorModel, thrustModel1, maxSetpointWater,
        true,  false, true
    );
    thruster2_ = new sf::HybridPropellerManager(
        "HybridProp2", propeller, propRadius,
        thrustCoeffAir, torqueCoeffAir, maxSetpointAir,
        rotorModel, thrustModel2, maxSetpointWater,
        true,  false, true
    );
    thruster3_ = new sf::HybridPropellerManager(
        "HybridProp3", propeller, propRadius,
        thrustCoeffAir, torqueCoeffAir, maxSetpointAir,
        rotorModel, thrustModel3, maxSetpointWater,
        false, false, true
    );
    thruster4_ = new sf::HybridPropellerManager(
        "HybridProp4", propeller, propRadius,
        thrustCoeffAir, torqueCoeffAir, maxSetpointAir,
        rotorModel, thrustModel4, maxSetpointWater,
        false, false, true
    );

    // 挂载到机身四角
    thruster1_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.5,0.0,-0.02)));
    thruster2_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(-0.5,0.0,-0.02)));
    thruster3_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.0,0.5,-0.02)));
    thruster4_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.0,-0.5,-0.02)));
    AddActuator(thruster1_);
    AddActuator(thruster2_);
    AddActuator(thruster3_);
    AddActuator(thruster4_);

    // 初始设定点可以先全部 0，由 PID 控制
    thruster1_->setSetpoint(0);
    thruster2_->setSetpoint(0);
    thruster3_->setSetpoint(0);
    thruster4_->setSetpoint(0);

    initial_pos_ = fuselage->getCGTransform().getOrigin();
    initialized = true;

    std::cout << "[BuildScenario] Fuselage phy.mode = "
              << (int)fuselage->getBodyPhysicsMode()   // ← 用 fuselage，而不是 main_body
              << std::endl;
}
    

void FluidDynamicsTestManager::SimulationStepCompleted(sf::Scalar timeStep)
{
    simulation_time_ += timeStep;

    // 获取机身实体
    sf::SolidEntity* main_body = (sf::SolidEntity*)getEntity("Fuselage");
    if (main_body == nullptr) {
        std::cout << "错误: 未找到机身实体!" << std::endl;
        return;
    }
    // 打印机身质量
    // std::cout << "机身质量: " << main_body->getMass() << " kg" << std::endl;
    // std::cout << "机身重力: " << main_body->getMass() * 9.8 << " N" << std::endl;

    // 只允许z轴平移，禁止x、y方向移动，禁止旋转
    main_body->getRigidBody()->setLinearFactor(btVector3(0, 0, 1));
    main_body->getRigidBody()->setAngularFactor(btVector3(0, 0, 0));

    // 获取螺旋桨状态
    sf::HybridPropellerManager* thruster1 = (sf::HybridPropellerManager*)getActuator("HybridProp1");
    sf::HybridPropellerManager* thruster2 = (sf::HybridPropellerManager*)getActuator("HybridProp2");
    sf::HybridPropellerManager* thruster3 = (sf::HybridPropellerManager*)getActuator("HybridProp3");
    sf::HybridPropellerManager* thruster4 = (sf::HybridPropellerManager*)getActuator("HybridProp4");


    /*
    // 统一打印四个推进器的过渡时间
    if (thruster1 && thruster2 && thruster3 && thruster4) {
        std::cout << "推进器穿越水面过渡时间(s): "
                  << thruster1->getCurrentTransitionTime() << ", "
                  << thruster2->getCurrentTransitionTime() << ", "
                  << thruster3->getCurrentTransitionTime() << ", "
                  << thruster4->getCurrentTransitionTime() << std::endl;
    }
    */

    // 获取机身位置和速度
    sf::Vector3 position, linearVelocity, angularVelocity;
    sf::Vector3 buoyancyForce, buoyancyTorque, totalForce, quadraticDrag, quadraticDragTorque, linearDrag, linearDragTorque;
    sf::Scalar Swet = 0, submergedVolume = 0;
    sf::Vector3 current_pos, constrained_pos; 

    // === 新增：计算当前位置(x,y)的海面高度 ===
    sf::Scalar wave_z = 0.0;

    if (main_body) {
        main_body->getHydrodynamicForces(
            buoyancyForce, buoyancyTorque,
            quadraticDrag, quadraticDragTorque,
            linearDrag, linearDragTorque
        );
        totalForce = main_body->getAppliedForce();
        position = main_body->getCGTransform().getOrigin();
        linearVelocity = main_body->getLinearVelocity();
        angularVelocity = main_body->getAngularVelocity();
        Swet = main_body->getWettedSurface();
        submergedVolume = main_body->getSubmergedVolume();
        current_pos = position;
        constrained_pos = sf::Vector3(current_pos.x(), current_pos.y(), current_pos.z());

        if (getOcean()) {
            wave_z = getOcean()->GetDepth(sf::Vector3(position.x(), position.y(), 0.0));
        }
    } else {
        position = linearVelocity = angularVelocity = buoyancyForce = buoyancyTorque = totalForce = quadraticDrag = quadraticDragTorque = linearDrag = linearDragTorque = sf::Vector3(0,0,0);
        Swet = submergedVolume = 0;
        current_pos = constrained_pos = sf::Vector3(0,0,0);
    }
    double current_z = position.z();

    // 获取湿表面和阻力系数
    sf::Vector3 Cd, Cf;
    if (main_body) main_body->getHydrodynamicCoefficients(Cd, Cf);
    sf::Vector3 fluidVel = getOcean()->GetFluidVelocity(position);

    if (!fuselage) {
        return;
    }

    // 使用机身的世界变换
    sf::Transform WT = fuselage->getGTransform();
    sf::Quaternion q  = WT.getRotation();
    sf::Vector3   pos = WT.getOrigin();
    sf::Vector3   euler = quatToEuler(q);

    // ====== 1. 计算线/角加速度（差分近似） ======
    static sf::Vector3 lastLinearVel(0, 0, 0);
    static sf::Vector3 lastAngularVel(0, 0, 0);

    sf::Vector3 linearAccel(0, 0, 0);
    sf::Vector3 angularAccel(0, 0, 0);
    if (timeStep > 0) {
        linearAccel  = (linearVelocity  - lastLinearVel)  / timeStep;
        angularAccel = (angularVelocity - lastAngularVel) / timeStep;
    }
    lastLinearVel  = linearVelocity;
    lastAngularVel = angularVelocity;

    // ====== 2. 获取各推进器推力 ======
    double T1 = (thruster1 ? thruster1->getThrust() : 0.0);
    double T2 = (thruster2 ? thruster2->getThrust() : 0.0);
    double T3 = (thruster3 ? thruster3->getThrust() : 0.0);
    double T4 = (thruster4 ? thruster4->getThrust() : 0.0);
    double Tsum = T1 + T2 + T3 + T4;

    // 获取各推进器转速 (RPM = omega * 30 / M_PI)
    double rpm1 = (thruster1 ? (thruster1->getOmega() * 30.0 / M_PI) : 0.0);
    double rpm2 = (thruster2 ? (thruster2->getOmega() * 30.0 / M_PI) : 0.0);
    double rpm3 = (thruster3 ? (thruster3->getOmega() * 30.0 / M_PI) : 0.0);
    double rpm4 = (thruster4 ? (thruster4->getOmega() * 30.0 / M_PI) : 0.0);

    // 获取各推进器混合相关参数
    double rho_eff_1 = (thruster1 ? thruster1->getRhoEff() : 0.0);
    double rho_eff_2 = (thruster2 ? thruster2->getRhoEff() : 0.0);
    double rho_eff_3 = (thruster3 ? thruster3->getRhoEff() : 0.0);
    double rho_eff_4 = (thruster4 ? thruster4->getRhoEff() : 0.0);
    
    // === 新增：获取扭矩并计算轴功率 (Shaft Power = |Torque| * |Omega|) ===
    double w1 = (thruster1 ? thruster1->getOmega() : 0.0);
    double w2 = (thruster2 ? thruster2->getOmega() : 0.0);
    double w3 = (thruster3 ? thruster3->getOmega() : 0.0);
    double w4 = (thruster4 ? thruster4->getOmega() : 0.0);
    
    double q1 = (thruster1 ? thruster1->getTorque() : 0.0);
    double q2 = (thruster2 ? thruster2->getTorque() : 0.0);
    double q3 = (thruster3 ? thruster3->getTorque() : 0.0);
    double q4 = (thruster4 ? thruster4->getTorque() : 0.0);
    
    double power1 = std::abs(q1 * w1);
    double power2 = std::abs(q2 * w2);
    double power3 = std::abs(q3 * w3);
    double power4 = std::abs(q4 * w4);

    double rho_ratio_1 = (thruster1 ? thruster1->getRhoRatioCorrected() : 0.0);
    double rho_ratio_2 = (thruster2 ? thruster2->getRhoRatioCorrected() : 0.0);
    double rho_ratio_3 = (thruster3 ? thruster3->getRhoRatioCorrected() : 0.0);
    double rho_ratio_4 = (thruster4 ? thruster4->getRhoRatioCorrected() : 0.0);

    double eff_ratio_1 = (thruster1 ? thruster1->getEffectiveRatio() : 0.0);
    double eff_ratio_2 = (thruster2 ? thruster2->getEffectiveRatio() : 0.0);
    double eff_ratio_3 = (thruster3 ? thruster3->getEffectiveRatio() : 0.0);
    double eff_ratio_4 = (thruster4 ? thruster4->getEffectiveRatio() : 0.0);

    double raw_T1 = (thruster1 ? thruster1->getRawThrust() : 0.0);
    double raw_T2 = (thruster2 ? thruster2->getRawThrust() : 0.0);
    double raw_T3 = (thruster3 ? thruster3->getRawThrust() : 0.0);
    double raw_T4 = (thruster4 ? thruster4->getRawThrust() : 0.0);

    double water_T1 = (thruster1 ? thruster1->getThrusterThrust() : 0.0);
    double water_T2 = (thruster2 ? thruster2->getThrusterThrust() : 0.0);
    double water_T3 = (thruster3 ? thruster3->getThrusterThrust() : 0.0);
    double water_T4 = (thruster4 ? thruster4->getThrusterThrust() : 0.0);

    double air_T1 = (thruster1 ? thruster1->getPropellerThrust() : 0.0);
    double air_T2 = (thruster2 ? thruster2->getPropellerThrust() : 0.0);
    double air_T3 = (thruster3 ? thruster3->getPropellerThrust() : 0.0);
    double air_T4 = (thruster4 ? thruster4->getPropellerThrust() : 0.0);

    // 姿态欧拉角（注意：这里用前面算好的 euler）
    double roll  = euler.x();
    double pitch = euler.y();
    double yaw   = euler.z();

    // ====== 3. 写入 CSV（限制记录时长） ======
    if (log_csv_enabled_) {
        static bool headerWritten    = false;
        static bool loggingFinished  = false;
        const double LOG_DURATION    = log_duration;

        // 超过 10 秒后，不再记录，只提示一次
        if (simulation_time_ > LOG_DURATION) {
            if (!loggingFinished) {
                std::cout << "[LOG] Logging stopped at t=" 
                          << simulation_time_ << " s (>" << LOG_DURATION << " s)" 
                          << std::endl;
                loggingFinished = true;
            }
            // 后面照常做控制，不再写 CSV
        } else {
            // 正常写 CSV
            std::string log_dir = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Thrust_test";
            if (const char* env_dir = std::getenv("SF_LOG_DIR")) {
                log_dir = env_dir;
            }
            const std::string log_file = log_dir + "/" + log_file_name + ".csv";

            std::error_code ec;
            std::filesystem::create_directories(log_dir, ec);
            if (ec) {
                std::cerr << "创建日志目录失败: " << log_dir
                        << " err=" << ec.message() << std::endl;
            }

            std::ofstream out(log_file, std::ios::app);
            if (!out.is_open()) {
                std::cerr << "无法打开 " << log_file << std::endl;
            } else {
                if (!headerWritten) {
                    out << "t,"
                        << "pos_x,pos_y,pos_z,"
                        << "roll,pitch,yaw,"
                        << "lin_vx,lin_vy,lin_vz,"
                        << "ang_vx,ang_vy,ang_vz,"
                        << "lin_ax,lin_ay,lin_az,"
                        << "ang_ax,ang_ay,ang_az,"
                        << "buoy_x,buoy_y,buoy_z," // 浮力，单位牛顿
                        << "Swet," // 湿表面 单位
                        << "wave_z,"
                        << "T1,T2,T3,T4,T_sum," // 推力，单位牛顿
                        << "RPM1,RPM2,RPM3,RPM4," // 增加RPM
                        << "Power1,Power2,Power3,Power4," // 增加轴功率
                        << "rho_eff_1,rho_eff_2,rho_eff_3,rho_eff_4,"
                        << "rho_ratio_1,rho_ratio_2,rho_ratio_3,rho_ratio_4,"
                        << "eff_ratio_1,eff_ratio_2,eff_ratio_3,eff_ratio_4,"
                        << "raw_T1,raw_T2,raw_T3,raw_T4,"
                        << "water_T1,water_T2,water_T3,water_T4,"
                        << "air_T1,air_T2,air_T3,air_T4"
                        << std::endl;
                    headerWritten = true;
                }

                out << std::fixed << std::setprecision(6);
                out << simulation_time_ << ","
                    // 位置（世界坐标）
                    << position.x() << "," << position.y() << "," << position.z() << ","
                    // 姿态欧拉角
                    << roll << "," << pitch << "," << yaw << ","
                    // 线速度
                    << linearVelocity.x() << "," << linearVelocity.y() << "," << linearVelocity.z() << ","
                    // 角速度
                    << angularVelocity.x() << "," << angularVelocity.y() << "," << angularVelocity.z() << ","
                    // 线加速度
                    << linearAccel.x() << "," << linearAccel.y() << "," << linearAccel.z() << ","
                    // 角加速度
                    << angularAccel.x() << "," << angularAccel.y() << "," << angularAccel.z() << ","
                    // 浮力
                    << buoyancyForce.x() << "," << buoyancyForce.y() << "," << buoyancyForce.z() << ","
                    // 湿表面
                    << Swet << ","
                    // 波面高度
                    << wave_z << ","
                    // 四个推进器推力及总和
                    << T1 << "," << T2 << "," << T3 << "," << T4 << "," << Tsum << ","
                    // 四个推进器的RPM
                    << rpm1 << "," << rpm2 << "," << rpm3 << "," << rpm4 << ","
                    // 四个推进器的轴功率
                    << power1 << "," << power2 << "," << power3 << "," << power4 << ","
                    // 新增的混合系数变量
                    << rho_eff_1 << "," << rho_eff_2 << "," << rho_eff_3 << "," << rho_eff_4 << ","
                    << rho_ratio_1 << "," << rho_ratio_2 << "," << rho_ratio_3 << "," << rho_ratio_4 << ","
                    << eff_ratio_1 << "," << eff_ratio_2 << "," << eff_ratio_3 << "," << eff_ratio_4 << ","
                    << raw_T1 << "," << raw_T2 << "," << raw_T3 << "," << raw_T4 << ","
                    << water_T1 << "," << water_T2 << "," << water_T3 << "," << water_T4 << ","
                    << air_T1 << "," << air_T2 << "," << air_T3 << "," << air_T4
                    << std::endl;
            }
        }
    }

    // ====== 目标与长程过程状态机 ======
    // 自定义参数（按需改）
    if (long_mission_enabled_) {
        const sf::Scalar hold_time = 1.5;   // 稳定判定需保持时间（秒）
        const sf::Scalar pos_tol   = 0.15;  // 位置误差阈值（米）
        const sf::Scalar vel_tol   = 0.08;  // 速度阈值（m/s）

        // 过程状态
        enum class MissionState {
            INIT,
            TAKE_OFF,
            MOVE_P1, DIVE_P1, ASCEND_P1,
            MOVE_P2, DIVE_P2, ASCEND_P2,
            MOVE_P3, DIVE_P3, ASCEND_P3,
            MOVE_P4, DIVE_P4, ASCEND_P4,
            RETURN_HOME, LAND
        };

        static MissionState state = MissionState::INIT;
        static sf::Scalar   hold_timer = 0.0;

        auto stateName = [](MissionState s) {
            switch (s) {
            case MissionState::INIT:        return "INIT";
            case MissionState::TAKE_OFF:    return "TAKE_OFF";
            // case MissionState::MOVE_P1:     return "MOVE_P1";
            // case MissionState::DIVE_P1:     return "DIVE_P1";
            // case MissionState::ASCEND_P1:   return "ASCEND_P1";
            // case MissionState::MOVE_P2:     return "MOVE_P2";
            // case MissionState::DIVE_P2:     return "DIVE_P2";
            // case MissionState::ASCEND_P2:   return "ASCEND_P2";
            // case MissionState::MOVE_P3:     return "MOVE_P3";
            // case MissionState::DIVE_P3:     return "DIVE_P3";
            // case MissionState::ASCEND_P3:   return "ASCEND_P3";
            // case MissionState::MOVE_P4:     return "MOVE_P4";
            // case MissionState::DIVE_P4:     return "DIVE_P4";
            // case MissionState::ASCEND_P4:   return "ASCEND_P4";
            // case MissionState::RETURN_HOME: return "RETURN_HOME";
            // case MissionState::LAND:        return "LAND";
            default:                        return "UNKNOWN";
            }
        };

        if (stepCounter % 50 == 0) {
            std::cout << "[STATE] " << stateName(state)
                      << " target=(" << targetX << "," << targetY << "," << targetAlt << ")"
                      << " pos=(" << pos.x() << "," << pos.y() << "," << pos.z() << ")"
                      << std::endl;
        }

        auto stable = [&](sf::Scalar tx, sf::Scalar ty, sf::Scalar tz, bool onlyZVel) {
            sf::Scalar dx = pos.x() - tx;
            sf::Scalar dy = pos.y() - ty;
            sf::Scalar dz = pos.z() - tz;

            bool pos_ok = (std::abs(dx) < pos_tol &&
                           std::abs(dy) < pos_tol &&
                           std::abs(dz) < pos_tol);

            bool vel_ok = false;
            if (onlyZVel) {
                vel_ok = (std::abs(linearVelocity.z()) < vel_tol);
            } else {
                vel_ok = (std::abs(linearVelocity.x()) < vel_tol &&
                          std::abs(linearVelocity.y()) < vel_tol &&
                          std::abs(linearVelocity.z()) < vel_tol);
            }

            if (pos_ok && vel_ok) hold_timer += timeStep;
            else hold_timer = 0.0;

            return hold_timer >= hold_time;
        };

        switch (state) {
        case MissionState::INIT:
            targetX = 0.0; targetY = 0.0; targetAlt = initAlt;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 10.0; state = MissionState::TAKE_OFF; }
            break;
        case MissionState::TAKE_OFF:
            targetX = 0.0; targetY = 0.0; targetAlt = z1;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::DIVE_P1; }
            break;
        // case MissionState::DIVE_P1:
        //     targetX = 0.0; targetY = 0.0; targetAlt = z2;
        //     // 保持在水中悬停，不再切换状态
        //     break;
        // case MissionState::MOVE_P1:
        //     targetX = -2.5; targetY = -2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::DIVE_P1; }
        //     break;
        // case MissionState::DIVE_P1:
        //     targetX = -2.5; targetY = -2.5; targetAlt = z2;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::ASCEND_P1; }
        //     break;
        // case MissionState::ASCEND_P1:
        //     targetX = -2.5; targetY = -2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_P2; }
        //     break;

        // case MissionState::MOVE_P2:
        //     targetX = 2.5; targetY = -2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::DIVE_P2; }
        //     break;
        // case MissionState::DIVE_P2:
        //     targetX = 2.5; targetY = -2.5; targetAlt = z2;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::ASCEND_P2; }
        //     break;
        // case MissionState::ASCEND_P2:
        //     targetX = 2.5; targetY = -2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_P3; }
        //     break;

        // case MissionState::MOVE_P3:
        //     targetX = 2.5; targetY = 2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::DIVE_P3; }
        //     break;
        // case MissionState::DIVE_P3:
        //     targetX = 2.5; targetY = 2.5; targetAlt = z2;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::ASCEND_P3; }
        //     break;
        // case MissionState::ASCEND_P3:
        //     targetX = 2.5; targetY = 2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_P4; }
        //     break;

        // case MissionState::MOVE_P4:
        //     targetX = -2.5; targetY = 2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::DIVE_P4; }
        //     break;
        // case MissionState::DIVE_P4:
        //     targetX = -2.5; targetY = 2.5; targetAlt = z2;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::ASCEND_P4; }
        //     break;
        // case MissionState::ASCEND_P4:
        //     targetX = -2.5; targetY = 2.5; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::RETURN_HOME; }
        //     break;
        // case MissionState::RETURN_HOME:
        //     targetX = 0.0; targetY = 0.0; targetAlt = z1;
        //     if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::LAND; }
        //     break;
        // case MissionState::LAND:
        //     targetX = 0.0; targetY = 0.0; targetAlt = initAlt; // 降落
        //     break;
        }
    }

    // ========= 匀速固定油门测试逻辑 =========
    static sf::Scalar custom_vz = -0.2;    // 可自定义: 匀速上升速度 (Z轴向上为负)
    static sf::Scalar custom_end_z = -0.5;   // 可自定义: 结束坐标 (空中)
    static sf::Scalar custom_throttle = 0.8; // 可自定义: 固定油门大小

    // 动态判断是否结束：速度为负（上升）时z要大于结束z，速度为正（下降）时z要小于结束z
    bool not_finished = (custom_vz < 0) ? (pos.z() > custom_end_z) : (pos.z() < custom_end_z);

    if (not_finished) {
        // 在结束坐标前，强制保持匀速上升
        main_body->getRigidBody()->setLinearVelocity(btVector3(0, 0, custom_vz));
        applyMix(custom_throttle, 0, 0, 0);
    } else {
        // 到达目标后停止运动并关闭推进器
        main_body->getRigidBody()->setLinearVelocity(btVector3(0, 0, 0));
        applyMix(custom_throttle, 0, 0, 0);
    }

    stepCounter++;
    return; // 提前返回，彻底关闭和绕过下方原有的 PID 控制器

    // ========= 新 PID 控制（采用 FlyingTestManager 思路） =========

    // *** 修改：带锁定的倾角保护 ***
    // 1.1 如果已经被杀掉，直接停转并返回，不再判断角度
    if (isKilled) {
        applyMix(0, 0, 0, 0);
        if(stepCounter % 50 == 0) std::cout << "[CTRL] KILLED (Tilt Protection)" << std::endl;
        return;
    }
    // 1.2 检查是否触发保护
    if(std::abs(euler.x()) > 2.0 || std::abs(euler.y()) > 2.0) {
        isKilled = true; // 永久锁定
        applyMix(0, 0, 0, 0);
        std::cout << "[CTRL] TRIGGERED TILT PROTECTION! MOTORS OFF." << std::endl;
        return;
    }

    // --- 环境检测与 PID 切换（改为三段式判断） ---
    sf::Scalar immersed = 0;
    if (thruster1_) immersed += thruster1_->getCurrentInWater() ? 1 : 0;
    if (thruster2_) immersed += thruster2_->getCurrentInWater() ? 1 : 0;
    if (thruster3_) immersed += thruster3_->getCurrentInWater() ? 1 : 0;
    if (thruster4_) immersed += thruster4_->getCurrentInWater() ? 1 : 0;

    // 根据入水螺旋桨的个数定义当前状态 (0:空气, 1~3:过渡, 4:水下)
    int currentMode = (immersed == 0) ? 0 : (immersed == 4 ? 2 : 1);
    bool inWater = (currentMode == 2);

    static int lastMode = -1;
    static bool isFirstRun = true;
    static sf::Scalar modeSwitchTimer = 0.0;  // 记录模式切换后经过的时间

    if (currentMode != lastMode || isFirstRun) {
        modeSwitchTimer = 0.0;  // 重新计时

        if (currentMode == 2) {
            std::cout << "[MODE] Switching to WATER Mode" << std::endl;
            setWaterPIDParams();
        } else if (currentMode == 0) {
            std::cout << "[MODE] Switching to AIR Mode" << std::endl;
            setAirPIDParams();
        } else {
            std::cout << "[MODE] Switching to TRANSITION Mode" << std::endl;
            setTransitionPIDParams();
        }
        lastMode = currentMode;
        isFirstRun = false;

        // 切换时把所有 PID 的积分清零，避免积累误差爆冲
        pidPosX.integ = 0;
        pidPosY.integ = 0;
        pidAlt.integ   = 0;
        pidRoll.integ  = 0;
        pidPitch.integ = 0;
        pidYawRate.integ = 0;
    } else {
        modeSwitchTimer += timeStep;
    }

    // --- 高度 PID ---
    sf::Scalar altErr = pos.z() - targetAlt;
    altErr = std::max(sf::Scalar(-1.0), std::min(sf::Scalar(1.0), altErr));

    sf::Scalar altOut = pidAlt.step(altErr, timeStep);

    pidAlt.integ = std::max(sf::Scalar(-0.15), std::min(sf::Scalar(0.15), pidAlt.integ));

    // 引入低通滤波器平滑入水状态，消除阶跃
    static sf::Scalar filtered_immersed = immersed;
    sf::Scalar alpha_immersed = 0.98; // 滤波系数，越接近1越平滑
    
    // 暂时取消滤波：
    // filtered_immersed = alpha_immersed * filtered_immersed + (1.0 - alpha_immersed) * immersed;
    filtered_immersed = immersed; 

    // 根据平滑后的入水比例平滑水下油门偏置
    sf::Scalar throttle = altOut;
    sf::Scalar waterThrottleBias = 0 * (filtered_immersed / 4.0); 
    throttle += waterThrottleBias;

    // --- 根据环境动态限幅油门 ---
    sf::Scalar dynamicThrottleMax = 1.0 + (5.0 * (filtered_immersed / 4.0)); // 线性计算限幅:全空为1.0，全水为6.0
    if (throttle >  dynamicThrottleMax) throttle =  dynamicThrottleMax;
    if (throttle < -dynamicThrottleMax) throttle = -dynamicThrottleMax;

    // --- 位置环 PID（XY -> 期望 roll/pitch） ---
    sf::Scalar xErr = targetX - pos.x();
    sf::Scalar yErr = targetY - pos.y();

    sf::Scalar desPitch = -pidPosX.step(xErr, timeStep); // +x => pitch forward
    sf::Scalar desRoll  = pidPosY.step(yErr, timeStep); // +y => roll right

    // 积分限幅
    pidPosX.integ = std::max(sf::Scalar(-0.3), std::min(sf::Scalar(0.3), pidPosX.integ));
    pidPosY.integ = std::max(sf::Scalar(-0.3), std::min(sf::Scalar(0.3), pidPosY.integ));

    // 最大倾角限制（约 20°）
    sf::Scalar maxTilt = 0.5;
    if (desPitch >  maxTilt) desPitch =  maxTilt;
    if (desPitch < -maxTilt) desPitch = -maxTilt;
    if (desRoll  >  maxTilt) desRoll  =  maxTilt;
    if (desRoll  < -maxTilt) desRoll  = -maxTilt;

    // --- 姿态 PID ---
    sf::Scalar rollOut  = 0;
    sf::Scalar pitchOut = 0;
    sf::Scalar yawOut   = 0;

    if (1) {
        sf::Scalar rollErr  = desRoll  - euler.x();
        sf::Scalar pitchErr = desPitch - euler.y();
        sf::Scalar yawErr   = targetYawRate - euler.z();

        while(yawErr >  M_PI) yawErr -= 2.0 * M_PI;
        while(yawErr < -M_PI) yawErr += 2.0 * M_PI;

        rollOut  = pidRoll.step(rollErr, timeStep);
        pitchOut = pidPitch.step(pitchErr, timeStep);
        yawOut   = pidYawRate.step(yawErr, timeStep);

        rollOut  = -rollOut;
        pitchOut = -pitchOut;
        yawOut   = -yawOut;

        sf::Scalar maxAtt = 0.1;
        sf::Scalar maxYaw = 0.15;

        if(rollOut  > maxAtt) rollOut  = maxAtt;  if(rollOut  < -maxAtt)  rollOut  = -maxAtt;
        if(pitchOut > maxAtt) pitchOut = maxAtt;  if(pitchOut < -maxAtt)  pitchOut = -maxAtt;
        if(yawOut   > maxYaw) yawOut   = maxYaw;  if(yawOut   < -maxYaw)  yawOut   = -maxYaw;
    }

    applyMix(throttle, rollOut, pitchOut, yawOut);

    // std::cout << "[CTRL] z=" << pos.z()
    //         << " x=" << pos.x()
    //         << " y=" << pos.y()
    //         << " yErr=" << yErr
    //         << " th=" << throttle
    //         << " r="  << euler.x()
    //         << " p="  << euler.y()
    //         << " y="  << euler.z()
    //         << (inWater ? " [WATER]" : " [AIR]") 
    //         << std::endl;

    stepCounter++;
}

FluidDynamicsTestManager::~FluidDynamicsTestManager(){
    if (executor_) executor_->cancel();
    if (spin_thread_.joinable()) spin_thread_.join();
}
