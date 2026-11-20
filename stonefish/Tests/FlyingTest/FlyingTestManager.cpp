/*    
    This file is a part of Stonefish.

    Stonefish is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Stonefish is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

//
//  FlyingTestManager.cpp
//  Stonefish
//
//  Created by Patryk Cieslak on 06/05/2019.
//  Copyright (c) 2019-2023 Patryk Cieslak. All rights reserved.
//

#include "FlyingTestManager.h"

#include <entities/solids/Polyhedron.h>
#include <entities/solids/Compound.h>
#include <entities/solids/Box.h>
#include <utils/UnitSystem.h>
#include <utils/SystemUtil.hpp>
#include <core/FeatherstoneRobot.h>
#include <sensors/scalar/IMU.h>
#include <sensors/scalar/Odometry.h>
#include <entities/statics/Plane.h>
#include <actuators/Propeller.h>
#include <entities/FeatherstoneEntity.h>
#include <algorithm>
#include <iostream>
#include <entities/forcefields/Jet.h>
#include <entities/forcefields/Uniform.h>
#include <entities/statics/Terrain.h>
#include <actuators/Light.h>
#include <core/NED.h>
#include <entities/statics/Obstacle.h>

sf::Vector3 FlyingTestManager::quatToEuler(const sf::Quaternion& q)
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

void FlyingTestManager::setAirPIDParams(){
    pidAlt = PIDCtrl(1, 1.375, 0.5);
    pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.2, 0.0, 0.1);
}

void FlyingTestManager::setWaterPIDParams(){
    pidAlt = PIDCtrl(0.001, 2.75, 2);
    pidRoll = PIDCtrl(0.002, 0.0, 0.1);
    pidPitch = PIDCtrl(0.002, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.002, 0.0, 0.1);
}

FlyingTestManager::FlyingTestManager(sf::Scalar stepsPerSecond)
: SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE)
{
    
}

void FlyingTestManager::BuildScenario()
{
    ///////MATERIALS////////
    CreateMaterial("Fiberglass", sf::UnitSystem::Density(sf::CGS, sf::MKS, 1.5), 0.3);
    CreateMaterial("Ground", 1000.0, 1.0);
    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.2);
    SetMaterialsInteraction("Fiberglass", "Ground", 0.7, 0.4);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);

    CreateMaterial("Dummy", sf::UnitSystem::Density(sf::CGS, sf::MKS, 0.9), 0.3);
    CreateMaterial("Fiberglass", sf::UnitSystem::Density(sf::CGS, sf::MKS, 1.5), 0.9);
    CreateMaterial("Rock", sf::UnitSystem::Density(sf::CGS, sf::MKS, 3.0), 0.6);
    SetMaterialsInteraction("Dummy", "Dummy", 0.5, 0.2);
    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.2);
    SetMaterialsInteraction("Rock", "Rock", 0.9, 0.7);
    SetMaterialsInteraction("Fiberglass", "Dummy", 0.5, 0.2);
    SetMaterialsInteraction("Rock", "Dummy", 0.6, 0.4);
    SetMaterialsInteraction("Rock", "Fiberglass", 0.6, 0.4);
    
    
    ///////LOOKS///////////
    CreateLook("grid", sf::Color::Gray(1.f), 0.8f, 0.f, 0.f, sf::GetShaderPath() + "grid.png");
    CreateLook("white", sf::Color::Gray(1.f), 0.9f, 0.0f, 0.f);
    CreateLook("propeller", sf::Color::RGB(1.f, 0.f, 0.f), 0.3f, 0.f, 0.f);
    
    CreateLook("yellow", sf::Color::RGB(1.f, 0.9f, 0.f), 0.3f, 0.f);
    CreateLook("grey", sf::Color::RGB(0.3f, 0.3f, 0.3f), 0.4f, 0.5f);
    CreateLook("seabed", sf::Color::RGB(0.7f, 0.7f, 0.5f), 0.9f, 0.f, 0.f, "", sf::GetDataPath() + "sand_normal.png");
    CreateLook("propeller", sf::Color::RGB(1.f, 1.f, 1.f), 0.3f, 0.f, 0.f, sf::GetDataPath() + "propeller_tex.png");
    CreateLook("black", sf::Color::RGB(0.1f, 0.1f, 0.1f), 0.4f, 0.5f);
    CreateLook("manipulator", sf::Color::RGB(0.2f, 0.15f, 0.1f), 0.6f, 0.8f);
    CreateLook("link4", sf::Color::RGB(1.f, 1.f, 1.f), 0.6f, 0.8f, 0.f, sf::GetDataPath() + "link4_tex.png");

    ////////OBJECTS    
    // //*** 大气环境 ***
    // getAtmosphere()->SetSunPosition(0.0, 60.0);

    // sf::Plane* floor = new sf::Plane("Floor", 10000, "Ground", "grid");
    // AddStaticEntity(floor, sf::Transform::getIdentity());

    // sf::BodyPhysicsSettings phy;
    // phy.mode = sf::BodyPhysicsMode::AERODYNAMIC;//大气：AERODYNAMIC；海洋：SUBMERGED
    // phy.collisions = true;
    // phy.buoyancy = true;
    
    //*** 海洋环境 ***
    // 1. 启用海洋环境   
    EnableOcean(-1.0);
    // 2. 设置水质（视觉效果）
    getOcean()->setWaterType(0.2);
    // 3. 添加垂直水流（模拟浮力或上升流）
    //getOcean()->AddVelocityField(new sf::Jet(sf::Vector3(0,0,1.0), sf::VY(), 0.3, 5.0));
    // 4. 添加均匀水流（模拟洋流）
    //getOcean()->AddVelocityField(new sf::Uniform(sf::Vector3(1.0,0.0,0.0)));
    // 5. 设置太阳位置（光照）
    getAtmosphere()->SetSunPosition(0.0, 60.0);
    // 6. 初始化地理坐标系 (NED)
    getNED()->Init(41.77737, 3.03376, 0.0);
    
    // 7. 添加海底地形
    sf::Terrain* seabed = new sf::Terrain("Seabed", sf::GetDataPath() + "terrain.png", 1.0, 1.0, 5.0, "Rock", "seabed", 5.f);
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0,0,15.0)));

    // 8. 添加障碍物
    sf::Obstacle* cyl = new sf::Obstacle("Cyl", 0.5, 5.0, sf::I4(), "Fiberglass", "seabed");
    AddStaticEntity(cyl, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(6.0,2.0,5.0)));
	
    
	sf::Light* spot = new sf::Light("Spot", 0.02, 50.0, sf::Color::BlackBody(5000.0), 100.0);
	spot->AttachToWorld(sf::Transform(sf::Quaternion(0,0,M_PI/3.0), sf::Vector3(0.0,0.0,1.0)));
	AddActuator(spot);
    
    sf::Light* omni = new sf::Light("Omni", 0.02, sf::Color::BlackBody(5000.0), 10000.0);
	omni->AttachToWorld(sf::Transform(sf::Quaternion(0,0,M_PI/3.0), sf::Vector3(2.0,2.0,0.5)));
	AddActuator(omni);

    // sf::BodyPhysicsSettings phy;
    // phy.mode = sf::BodyPhysicsMode::AERODYNAMIC;//大气：AERODYNAMIC；海洋：SUBMERGED
    // phy.collisions = true;
    // phy.buoyancy = true;


    // auto propMesh = std::make_shared<sf::Polyhedron>("PropellerMesh", phy,
    //     sf::GetDataPath()+"propeller_air.obj", sf::Scalar(1), sf::I4(), "Fiberglass", "propeller");

    // auto thrustModel = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 20.0);
    // auto rotorModel = std::make_shared<sf::MechanicalPI>(0.01, 8.0, 3.0, 2.0);

    // // 创建四个Hybrid推进器
    // thruster1_ = new sf::HybridPropellerManager(
    //     "HybridProp1", propMesh, 0.2,
    //     0.1, 0.01, 10000,
    //     rotorModel, thrustModel, 100,
    //     true, false, true
    // );
    // thruster2_ = new sf::HybridPropellerManager(
    //     "HybridProp2", propMesh, 0.2,
    //     0.1, 0.01, 10000,
    //     rotorModel, thrustModel, 100,
    //     true, false, true
    // );
    // thruster3_ = new sf::HybridPropellerManager(
    //     "HybridProp3", propMesh, 0.2,
    //     0.1, 0.01, 10000,
    //     rotorModel, thrustModel, 100,
    //     false, false, true
    // );
    // thruster4_ = new sf::HybridPropellerManager(
    //     "HybridProp4", propMesh, 0.2,
    //     0.1, 0.01, 10000,
    //     rotorModel, thrustModel, 100,
    //     false, false, true
    // );

    // sf::Box* armX = new sf::Box("ArmX", phy, sf::Vector3(1.0,0.01,0.01), sf::I4(), "Fiberglass","white");
    // sf::Box* armY = new sf::Box("ArmY", phy, sf::Vector3(0.01,1.0,0.01), sf::I4(), "Fiberglass","white");

    // fuselage = new sf::Compound("Fuselage", phy, armX, sf::I4());
    // fuselage->AddExternalPart(armY, sf::I4());

    // quadCopter = new sf::FeatherstoneRobot("Quadcopter");
    // quadCopter->DefineLinks(fuselage);
    // quadCopter->BuildKinematicStructure();

    // quadCopter->AddLinkActuator(thruster1_, "Fuselage", sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.5,0.0,-0.02)));
    // quadCopter->AddLinkActuator(thruster2_, "Fuselage", sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(-0.5,0.0,-0.02)));
    // quadCopter->AddLinkActuator(thruster3_, "Fuselage", sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.0,0.5,-0.02)));
    // quadCopter->AddLinkActuator(thruster4_, "Fuselage", sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.0,-0.5,-0.02)));

    // 3. 机身和螺旋桨
    sf::BodyPhysicsSettings phy;
    phy.mode = sf::BodyPhysicsMode::AERODYNAMIC; // 暂时用 AERODYNAMIC，也可改 SUBMERGED
    phy.collisions = true;
    phy.buoyancy   = true;

    sf::Box* arm1 = new sf::Box("Arm1", phy, sf::Vector3(1.0,0.01,0.01),
                                sf::I4(), "Fiberglass", "white");
    sf::Box* arm2 = new sf::Box("Arm2", phy, sf::Vector3(0.01,1.0,0.01),
                                sf::I4(), "Fiberglass", "white");

    // 注意：这里不要再写 sf::Compound*，而是直接赋给“成员” fuselage
    fuselage = new sf::Compound("Fuselage", phy, arm1, sf::I4());
    fuselage->AddExternalPart(arm2, sf::I4());
    AddSolidEntity(fuselage, sf::Transform(sf::IQ(), sf::Vector3(0,0,1)));

    // 螺旋桨3D模型
    std::shared_ptr<sf::Polyhedron> propeller = std::make_shared<sf::Polyhedron>(
        "Propeller1", phy,
        sf::GetDataPath() + "propeller_air.obj",
        sf::Scalar(1), sf::I4(), "Fiberglass", "propeller");

    auto thrustModel = std::make_shared<sf::FDThrust>(
        0.2, 0.1, 0.1, 0.05, true, 20.0);
    auto rotorModel  = std::make_shared<sf::MechanicalPI>(
        0.01, 8.0, 3.0, 2.0);

    // 创建四个Hybrid推进器
    thruster1_ = new sf::HybridPropellerManager(
        "HybridProp1", propeller, 0.2,
        0.1, 0.01, 10000,
        rotorModel, thrustModel, 100,
        true, false, true
    );
    thruster2_ = new sf::HybridPropellerManager(
        "HybridProp2", propeller, 0.2,
        0.1, 0.01, 10000,
        rotorModel, thrustModel, 100,
        true, false, true
    );
    thruster3_ = new sf::HybridPropellerManager(
        "HybridProp3", propeller, 0.2,
        0.1, 0.01, 10000,
        rotorModel, thrustModel, 100,
        true, false, true
    );
    thruster4_ = new sf::HybridPropellerManager(
        "HybridProp4", propeller, 0.2,
        0.1, 0.01, 10000,
        rotorModel, thrustModel, 100,
        true, false, true
    );

    // 挂载到机身四角（纯刚体 AttachToSolid）
    thruster1_->AttachToSolid(
        fuselage,
        sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3( 0.5, 0.0,-0.02)));
    thruster2_->AttachToSolid(
        fuselage,
        sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(-0.5, 0.0,-0.02)));
    thruster3_->AttachToSolid(
        fuselage,
        sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3( 0.0, 0.5,-0.02)));
    thruster4_->AttachToSolid(
        fuselage,
        sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3( 0.0,-0.5,-0.02)));

    AddActuator(thruster1_);
    AddActuator(thruster2_);
    AddActuator(thruster3_);
    AddActuator(thruster4_);

    // ==== 暂时不要用 FeatherstoneRobot 和 quadCopter，避免空指针 ====
    // imu 可以以后直接 AttachToSolid（如果需要 IMU 数据）
    // imu = new sf::IMU("IMU");
    // imu->AttachToSolid(fuselage, sf::Transform::getIdentity());
    // AddSensor(imu);

    quadCopter = nullptr;      // 明确置空，避免误用
    fuselageLinkIndex = -1;
    initialized = true;
}

void FlyingTestManager::applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd)
{
    sf::Scalar kRoll  = 0.2;
    sf::Scalar kPitch = 0.2;
    sf::Scalar kYaw   = 0.5;

    // 1. 计算所需的推力大小 (全部为正值)
    sf::Scalar thrust1 = th - kPitch*pitchCmd - kYaw*yawCmd; // Front
    sf::Scalar thrust2 = th + kPitch*pitchCmd - kYaw*yawCmd; // Back
    sf::Scalar thrust3 = th + kRoll*rollCmd   + kYaw*yawCmd; // Right
    sf::Scalar thrust4 = th - kRoll*rollCmd   + kYaw*yawCmd; // Left

    // 2. 限制推力范围 (0.0 到 1.0)
    auto clamp = [&](sf::Scalar v) { 
        if(v > maxSp) v = maxSp; 
        if(v < minSp) v = minSp; 
        return v; 
    };

    // 3. 应用符号修正并设置给电机
    // CW 电机直接给正值，CCW 电机给负值
    if(thruster1_) thruster1_->setSetpoint(1);
    if(thruster2_) thruster2_->setSetpoint(1);
    if(thruster3_) thruster3_->setSetpoint(1);
    if(thruster4_) thruster4_->setSetpoint(1);
}

void FlyingTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if(!fuselage) return;

    // 不再使用 quadCopter
    // sf::Transform C2W = quadCopter->getTransform();
    // sf::Transform O2C = fuselage->getO2CTransform();
    // sf::Transform WT  = C2W * O2C;

    sf::Transform WT = fuselage->getGTransform();
    sf::Quaternion q  = WT.getRotation();
    sf::Vector3   pos = WT.getOrigin();
    sf::Vector3   euler = quatToEuler(q);

    // // *** 修改：带锁定的倾角保护 ***
    // // 1.1 如果已经被杀掉，直接停转并返回，不再判断角度
    // if (isKilled) {
    //     applyMix(0, 0, 0, 0);
    //     if(stepCounter % 50 == 0) std::cout << "[CTRL] KILLED (Tilt Protection)" << std::endl;
    //     return;
    // }
    // // 1.2 检查是否触发保护
    // if(std::abs(euler.x()) > 1.0 || std::abs(euler.y()) > 1.0) {
    //     isKilled = true; // 永久锁定
    //     applyMix(0, 0, 0, 0);
    //     std::cout << "[CTRL] TRIGGERED TILT PROTECTION! MOTORS OFF." << std::endl;
    //     return;
    // }

    // ==================== 环境检测与 PID 切换 ====================
    bool inWater = false;
    // 只要有一个推进器在水中，就认为进入水下模式
    if (thruster1_ && thruster1_->getCurrentInWater()) inWater = true;
    else if (thruster2_ && thruster2_->getCurrentInWater()) inWater = true;
    else if (thruster3_ && thruster3_->getCurrentInWater()) inWater = true;
    else if (thruster4_ && thruster4_->getCurrentInWater()) inWater = true;

    // 使用静态变量记录上一次的状态 (如果你没在头文件加成员变量)
    static bool wasInWater = false; 
    static bool isFirstRun = true;

    // 仅在状态改变时，或者第一次运行时应用参数
    if (inWater != wasInWater || isFirstRun) {
        if (inWater) {
            std::cout << "[MODE] Switching to WATER Mode" << std::endl;
            setWaterPIDParams();
        } 
        else {
            std::cout << "[MODE] Switching to AIR Mode" << std::endl;
            setAirPIDParams();
        }
        wasInWater = inWater;
        isFirstRun = false;
    }
    // ===========================================================

    // static bool isFirstRun = true;
    // if (isFirstRun) {
    //     std::cout << "[MODE] Initializing in AIR Mode" << std::endl;
        
    //     setAirPIDParams();
    //     applyMix(0, 0, 0, 0);

    //     isFirstRun = false;
    // }

    // 2. 高度控制 (增加 D 项阻尼，减小 P)
    sf::Scalar altErr = pos.z() - targetAlt; 
    altErr = std::max(sf::Scalar(-1.0), std::min(sf::Scalar(1.0), altErr));

    sf::Scalar altOut = pidAlt.step(altErr, dt);
    // 积分限幅
    pidAlt.integ = std::max(sf::Scalar(-0.15), std::min(sf::Scalar(0.15), pidAlt.integ));

    sf::Scalar throttle = altOut;

    // 软启动：前 N 步内将油门从 0 平滑拉到控 制输出
    const int softStartSteps = 1000; // 2 秒，假设 100 Hz
    if (stepCounter < softStartSteps) {
        sf::Scalar factor = sf::Scalar(stepCounter) / sf::Scalar(softStartSteps);
        // 一开始不要怠速，直接允许从 0.0 起
        throttle *= factor;
    }
    
    // 修改：根据环境应用不同的油门限制
    if (inWater) {
        // === 水下模式 ===
        // 1. 绝对不能有最小怠速 (0.2)，必须允许为 0
        // 2. 允许负油门 (用于下潜或对抗浮力)
        // 3. 上限也要限制，防止推力过大
        if(throttle > 0.5) throttle = 0.5;
        if(throttle < -0.5) throttle = -0.5;  
    } 
    else {
        // === 空中模式 ===
        // 保持原有的怠速逻辑
        if(throttle > 0.5) throttle = 0.5;
        if(throttle < 0.2) throttle = 0.2; // 空中需要怠速
    }

    // 3. 姿态控制
    sf::Scalar rollErr  = targetRoll  - euler.x();
    sf::Scalar pitchErr = targetPitch - euler.y();
    sf::Scalar yawErr = targetYawRate - euler.z();

    // 角度解包 (-PI ~ PI)
    while(yawErr > M_PI) yawErr -= 2.0 * M_PI;
    while(yawErr < -M_PI) yawErr += 2.0 * M_PI;

    sf::Scalar rollOut  = pidRoll.step(rollErr, dt);
    sf::Scalar pitchOut = pidPitch.step(pitchErr, dt);
    sf::Scalar yawOut   = pidYawRate.step(yawErr, dt);

    // *** 保持 PID 反转：这是防止翻转的关键 ***
    rollOut = -rollOut; 
    pitchOut = -pitchOut;
    yawOut = -yawOut; // 如果发现自旋方向反了，请取消注释此行

    // *** 严格限制姿态输出幅度，防止震荡 ***
    sf::Scalar maxAtt = 0.1; // 限制在 0.1 以内 (非常温和)
    sf::Scalar maxYaw = 0.15;

    if(rollOut > maxAtt) rollOut = maxAtt; if(rollOut < -maxAtt) rollOut = -maxAtt;
    if(pitchOut > maxAtt) pitchOut = maxAtt; if(pitchOut < -maxAtt) pitchOut = -maxAtt;
    if(yawOut > maxYaw) yawOut = maxYaw; if(yawOut < -maxYaw) yawOut = -maxYaw;

    //applyMix(throttle, rollOut, pitchOut, yawOut);
    //applyMix(0, 0, 0, 0); 
    // 暂时直接用对称混控，只传高度 throttle：
    applyMix(1, 0, 0, 0);

    //std::cout << "RPM: " << thruster1_->getOmega() * 9.55 << std::endl; // rad/s -> rpm

    std::cout << "[CTRL] z=" << pos.z()
                    << " th=" << throttle
                    << " r=" << euler.x()
                    << " p=" << euler.y()
                    << " y=" << euler.z()
                    << std::endl;

    if(stepCounter % 50 == 0)
    {
        // *** 新增：手动计算 BodyFluidPosition ***
        std::string stateStr = "N/A";
        if(fuselage && getOcean())
        {
            sf::Vector3 min, max;
            fuselage->getAABB(min, max); // 获取机身在世界坐标系下的包围盒
            sf::Vector3 d = max - min;
            
            int uw = 0; // 记录在水下的顶点数
            auto ocn = getOcean();
            // Lambda: 检查点是否在水下 (深度 > 0)
            auto check = [&](const sf::Vector3& p){ return ocn->GetDepth(p) > 0.0; };
            
            // 检查包围盒的 8 个顶点
            if(check(min)) uw++;
            if(check(max)) uw++;
            if(check(min + sf::Vector3(d.x(), 0, 0))) uw++;
            if(check(min + sf::Vector3(0, d.y(), 0))) uw++;
            if(check(min + sf::Vector3(d.x(), d.y(), 0))) uw++;
            if(check(min + sf::Vector3(0, 0, d.z()))) uw++;
            if(check(min + sf::Vector3(d.x(), 0, d.z()))) uw++;
            if(check(min + sf::Vector3(0, d.y(), d.z()))) uw++;

            if(uw == 0) stateStr = "OUTSIDE (Air)";
            else if(uw == 8) stateStr = "INSIDE (Water)";
            else stateStr = "CROSSING (Surface)";
        }

        // std::cout << "[CTRL] z=" << pos.z()
        //             << " th=" << throttle
        //             << " r=" << euler.x()
        //             << " p=" << euler.y()
        //             << " y=" << euler.z()
        //             << " \nState=" << stateStr << std::endl;

        // // === 新增：打印推进器水下状态 ===
        // std::cout << "[PROP] InWater: "
        //           << "T1=" << (thruster1_ ? thruster1_->getCurrentInWater() : 0) << " "
        //           << "T2=" << (thruster2_ ? thruster2_->getCurrentInWater() : 0) << " "
        //           << "T3=" << (thruster3_ ? thruster3_->getCurrentInWater() : 0) << " "
        //           << "T4=" << (thruster4_ ? thruster4_->getCurrentInWater() : 0) 
        //           << std::endl;
        // // ==============================

        // 计算推力效率 (Thrust per RPM)
        float rpm = thruster1_->getOmega() * 9.55f;
        float thrust = thruster1_->getThrust();
        float efficiency = (std::abs(rpm) > 1.0) ? (thrust / rpm) : 0.0f;

        // std::cout << "[PHYSICS] RPM: " << (int)rpm 
        //           << " | Thrust: " << thrust 
        //           << " | Ratio: " << efficiency 
        //           << " (" << (inWater ? "WATER" : "AIR") << ")" << std::endl;

    }

    stepCounter++;
}