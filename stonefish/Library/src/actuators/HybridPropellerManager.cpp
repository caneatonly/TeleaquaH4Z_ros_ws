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
//  HybridPropellerManager.cpp
//  Stonefish
//
//  Copyright (c) 2024-2025 [Your Name]. All rights reserved.
//

#include "actuators/HybridPropellerManager.h"
#include "core/SimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/OpenGLContent.h"
#include "core/GraphicalSimulationApp.h"
#include "graphics/OpenGLPipeline.h"
#include <iostream>
#include <vector>
#include <omp.h>  // 添加OpenMP头文件
#include <math.h>
#include <immintrin.h> 
#include <algorithm> 
#include <cstdlib>

namespace sf
{

HybridPropellerManager::HybridPropellerManager(
    std::string uniqueName,
    std::shared_ptr<SolidEntity> propeller,    // 螺旋桨实体
    Scalar diameter,                                                        // 直径
    Scalar thrustCoeffAir, Scalar torqueCoeffAir, Scalar maxRPMAir,         // 空气推力系数  空气力矩系数  空气最大转速
    std::shared_ptr<RotorDynamics> rotorDynamicsWater,                      // 水下电机动力学模型
    std::shared_ptr<ThrustModel> thrustModelWater,                          // 水下推力模型
    Scalar maxSetpointWater,                                                // 水下最大控制输入
    bool rightHand, bool inverted, bool normalizedSetpoint,
    bool reverseForceDirection,
    std::shared_ptr<const AirPropellerCalibration> airCalibration
    
)
    : LinkActuator(uniqueName)
{
    RH_ = rightHand; 
    inv_ = inverted;
    normalized_ = normalizedSetpoint;
    forceDirectionSign_ = reverseForceDirection ? Scalar(-1) : Scalar(1);

    diameter_ = diameter;   // ── 新增：存储直径供 Update() 中的物理公式使用 ──

    setpoint_ = thrust_ = torque_ = omega_ = Scalar(0);

    rho_eff_ = Scalar(1000.0); // 新增：初始化有效密度为水密度
    effectiveRatio_ = Scalar(0.0); // 新增：初始化有效比率
    submergedRatioFiltered_ = Scalar(0.0); // 滤波后的浸没比例
    submergedRatioRaw_ = Scalar(0.0);
    submergedRatioInitialized_ = false;
    prevDepth_ = Scalar(0.0);
    depthInitialized_ = false;
    isExiting_ = false;
    outputInitialized_ = false;
    if (const char* env = std::getenv("SF_HYBRID_SUBMERSION_TAU")) {
        submersionTau_ = std::max(Scalar(0.001), Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_HYBRID_RHO_TAU")) {
        rhoTau_ = std::max(Scalar(0.001), Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_HYBRID_THRUST_TAU")) {
        thrustTau_ = std::max(Scalar(0.001), Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_HYBRID_TORQUE_TAU")) {
        torqueTau_ = std::max(Scalar(0.001), Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_HYBRID_OMEGA_TAU")) {
        omegaTau_ = std::max(Scalar(0.001), Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_HYBRID_THRUST_SLEW_DOWN")) {
        thrustSlewDownRate_ = btClamped(Scalar(std::stod(env)), Scalar(0.1), Scalar(200.0));
    }
    if (const char* env = std::getenv("SF_HYBRID_THRUST_SLEW_UP")) {
        thrustSlewUpRate_ = btClamped(Scalar(std::stod(env)), Scalar(0.1), Scalar(500.0));
    }
    if (const char* env = std::getenv("SF_HYBRID_AIR_PREVIEW_LIMIT")) {
        airPreviewLimit_ = btClamped(Scalar(std::stod(env)), Scalar(0.02), Scalar(1.0));
    }

    thrustModelWater_ = thrustModelWater; // 保存指针以供后续实时更新密度

    solid_ = propeller; // 存储 SolidEntity
    faceMeshPrecomputed_ = false; // 初始化预计算标志

    // 初始化外观ID
    lookIdRH_ = -1;
    lookIdLH_ = -1;
    // 创建水下 Thruster
    thruster_ = std::make_shared<Thruster>(
        uniqueName + "_Thruster", propeller, rotorDynamicsWater, 
        thrustModelWater, diameter, rightHand, maxSetpointWater, 
        inverted, normalizedSetpoint);
    thruster_->setApplyForces(false);
    thruster_->setRelativeActuatorFrame(o2a);

    // 创建空中 Propeller
    propeller_ = std::make_shared<Propeller>(uniqueName + "_Propeller", propeller, diameter, 
                                            thrustCoeffAir, torqueCoeffAir, maxRPMAir, 
                                            rightHand, inverted, std::move(airCalibration));
    propeller_->setApplyForces(false);
    propeller_->setRelativeActuatorFrame(o2a);

    // 确保螺旋桨有图形对象
    propeller->BuildGraphicalObject();

    // Start neutral; the first Update() samples the actual ocean/air state.
    transitionFactor_ = 0.0;
    
    // 预计算网格面积
    precomputeMeshAreas();

     // 创建外观（仅在图形模式下）
    if(SimulationApp::getApp()->hasGraphics())
    {
        GraphicalSimulationApp* app = (GraphicalSimulationApp*)SimulationApp::getApp();
        OpenGLContent* content = app->getGLPipeline()->getContent();
        
        // 创建右旋螺旋桨外观（红色）
        std::string lookNameRH = content->CreateSimpleLook("propeller_rh", 
            glm::vec3(1.0f, 0.0f, 0.0f), 0.3f, 0.f, 0.f, "");
        lookIdRH_ = content->getLookId(lookNameRH);

        // 创建左旋螺旋桨外观（蓝色）
        std::string lookNameLH = content->CreateSimpleLook("propeller_lh", 
            glm::vec3(0.0f, 0.0f, 1.0f), 0.3f, 0.f, 0.f, "");
        lookIdLH_ = content->getLookId(lookNameLH);
            }
}

void HybridPropellerManager::precomputeMeshAreas()
{
    if (solid_ == nullptr) {
        std::cout << "[precompute] solid_ is nullptr\n";
        return;
    }
    
    const Mesh* mesh = solid_->getPhysicsMesh();
    if (mesh == nullptr) {
        std::cout << "[precompute] physics mesh is nullptr\n";
        return;
    }
        
    triangleAreas_.clear();
    triangleAreas_.resize(mesh->faces.size());
    totalSurfaceArea_ = Scalar(0);
    
    const size_t numFaces = mesh->faces.size();

    // 使用OpenMP并行计算所有三角面片面积
    #pragma omp parallel for reduction(+:totalSurfaceArea_)
    for (int i = 0; i < static_cast<int>(numFaces); ++i)
    {
        glm::vec3 p1gl = mesh->getVertexPos(i, 0);
        glm::vec3 p2gl = mesh->getVertexPos(i, 1);
        glm::vec3 p3gl = mesh->getVertexPos(i, 2);
        
        glm::vec3 edge1 = p2gl - p1gl;
        glm::vec3 edge2 = p3gl - p1gl;
        glm::vec3 crossProduct = glm::cross(edge1, edge2);
        Scalar area = 0.5f * glm::length(crossProduct);
        
        triangleAreas_[i] = area;
        totalSurfaceArea_ += area;
    }
    
    std::cout << "[precompute] totalSurfaceArea_ = " << totalSurfaceArea_ << std::endl;
    faceMeshPrecomputed_ = true;
}
// 用AVX2加速向量叉乘计算（不改变结果）
inline glm::vec3 crossSIMD(const glm::vec3& a, const glm::vec3& b)
{
    __m256 aVec = _mm256_set_ps(0, a.z, a.y, a.x, 0, 0, 0, 0);
    __m256 bVec = _mm256_set_ps(0, b.z, b.y, b.x, 0, 0, 0, 0);
    __m256 cross = _mm256_sub_ps(
        _mm256_mul_ps(_mm256_shuffle_ps(aVec, aVec, _MM_SHUFFLE(3,2,0,1)), 
                      _mm256_shuffle_ps(bVec, bVec, _MM_SHUFFLE(3,2,1,0))),
        _mm256_mul_ps(_mm256_shuffle_ps(aVec, aVec, _MM_SHUFFLE(3,2,1,0)), 
                      _mm256_shuffle_ps(bVec, bVec, _MM_SHUFFLE(3,2,0,1)))
    );
    float res[8];
    _mm256_storeu_ps(res, cross);
    return glm::vec3(res[0], res[1], res[2]); // 提取x,y,z分量
}

// 用SIMD加速向量插值计算（不改变结果）
inline glm::vec3 mixSIMD(const glm::vec3& a, const glm::vec3& b, Scalar t)
{
    __m256 aVec = _mm256_set_ps(0, a.z, a.y, a.x, 0, 0, 0, 0);
    __m256 bVec = _mm256_set_ps(0, b.z, b.y, b.x, 0, 0, 0, 0);
    __m256 tVec = _mm256_set1_ps(t);
    __m256 resVec = _mm256_add_ps(aVec, _mm256_mul_ps(_mm256_sub_ps(bVec, aVec), tVec));
    float res[8];
    _mm256_storeu_ps(res, resVec);
    return glm::vec3(res[0], res[1], res[2]);
}

Scalar HybridPropellerManager::calculateTriangleSubmergedArea(
    const glm::vec3& p1, const glm::vec3& p2, const glm::vec3& p3,
    GLfloat depth1, GLfloat depth2, GLfloat depth3,
    Scalar originalArea) const
{
    // Count how many vertices are submerged (depth >= 0).
    int submergedCount = 0;
    if (depth1 >= 0.0f) submergedCount++;
    if (depth2 >= 0.0f) submergedCount++;
    if (depth3 >= 0.0f) submergedCount++;

    // Case 1: All vertices are above water.
    if (submergedCount == 0)
    {
        return Scalar(0.0);
    }
    // Case 2: All vertices are submerged.
    else if (submergedCount == 3)
    {
        return originalArea;
    }
    // Case 3: One vertex is submerged (forms a small submerged triangle).
    else if (submergedCount == 1)
    {
        // Identify which vertex is the submerged one.
        // The goal is to find the ratio along the two edges connected to this vertex
        // where they intersect the water surface.
        if (depth1 >= 0.0f)
        {
            // p1 is submerged. Calculate intersection ratios for edges p1-p2 and p1-p3.
            Scalar ratio1 = depth1 / (depth1 - depth2);
            Scalar ratio2 = depth1 / (depth1 - depth3);
            return originalArea * ratio1 * ratio2;
        }
        else if (depth2 >= 0.0f)
        {
            // p2 is submerged. Calculate intersection ratios for edges p2-p1 and p2-p3.
            Scalar ratio1 = depth2 / (depth2 - depth1);
            Scalar ratio2 = depth2 / (depth2 - depth3);
            return originalArea * ratio1 * ratio2;
        }
        else // depth3 >= 0.0f
        {
            // p3 is submerged. Calculate intersection ratios for edges p3-p1 and p3-p2.
            Scalar ratio1 = depth3 / (depth3 - depth1);
            Scalar ratio2 = depth3 / (depth3 - depth2);
            return originalArea * ratio1 * ratio2;
        }
    }
    // Case 4: Two vertices are submerged (forms a submerged trapezoid).
    else // submergedCount == 2
    {
        // This is the inverse of the submergedCount == 1 case.
        // We find the small triangle that is *above* the water and subtract its area
        // from the total area.
        if (depth1 < 0.0f)
        {
            // p1 is above water. Calculate the area of the small unsubmerged triangle.
            Scalar ratio1 = -depth1 / (depth2 - depth1);
            Scalar ratio2 = -depth1 / (depth3 - depth1);
            return originalArea * (1.0f - ratio1 * ratio2);
        }
        else if (depth2 < 0.0f)
        {
            // p2 is above water.
            Scalar ratio1 = -depth2 / (depth1 - depth2);
            Scalar ratio2 = -depth2 / (depth3 - depth2);
            return originalArea * (1.0f - ratio1 * ratio2);
        }
        else // depth3 < 0.0f
        {
            // p3 is above water.
            Scalar ratio1 = -depth3 / (depth1 - depth3);
            Scalar ratio2 = -depth3 / (depth2 - depth3);
            return originalArea * (1.0f - ratio1 * ratio2);
        }
    }
}
void HybridPropellerManager::setSetpoint(Scalar s)
{
    if (inv_) s *= Scalar(-1);
    setpoint_ = normalized_ ? btClamped(s, Scalar(-1), Scalar(1)) : btClamped(s, -thruster_->getSetpointLimit(), thruster_->getSetpointLimit());
    thruster_->setSetpoint(setpoint_);
    Scalar limit = thruster_->getSetpointLimit();
    Scalar normalsizedsetpoint;
    if(normalized_){
        normalsizedsetpoint = btClamped(s, Scalar(-1), Scalar(1));
    }
    else{
        normalsizedsetpoint=btClamped(s/limit,Scalar(-1),Scalar(1));
    }
    propeller_->setSetpoint(normalsizedsetpoint);
}

Scalar HybridPropellerManager::getSetpoint() const
{
    return inv_ ? -setpoint_ : setpoint_;
}

Scalar HybridPropellerManager::getAngle() const
{
    return currentInWater_ ? thruster_->getAngle() : propeller_->getAngle();
}

Scalar HybridPropellerManager::getOmega() const
{
   return omega_;
}

Scalar HybridPropellerManager::getThrust() const
{
    return thrust_;
}

Scalar HybridPropellerManager::getTorque() const
{
    return torque_;
}

Vector3 HybridPropellerManager::getWorldForceAxis() const
{
    if (attach == nullptr) {
        return Vector3(0, 0, 0);
    }
    const Transform propTrans = attach->getOTransform() * o2a;
    return forceDirectionSign_ * propTrans.getBasis().getColumn(0);
}

void HybridPropellerManager::ForceStop()
{
    setpoint_ = Scalar(0);
    thrust_ = Scalar(0);
    torque_ = Scalar(0);
    omega_ = Scalar(0);
    raw_thrust_ = Scalar(0);
    thrusterThrust_ = Scalar(0);
    propellerThrust_ = Scalar(0);
    outputInitialized_ = false;
    if (thruster_) {
        thruster_->ForceStop();
    }
    if (propeller_) {
        propeller_->ForceStop();
    }
}

bool HybridPropellerManager::isPropellerRight() const
{
    return RH_;
}

void HybridPropellerManager::Update(Scalar dt)
{
    Actuator::Update(dt);

    if (attach == nullptr)
        return;

    auto firstOrderAlpha = [](Scalar step, Scalar tau) {
        if (step <= Scalar(0)) return Scalar(1);
        return btClamped(step / (tau + step), Scalar(0), Scalar(1));
    };

    // 获取环境
    SimulationManager* sim = SimulationApp::getApp()->getSimulationManager();
    Ocean* ocn = sim->getOcean();
    Atmosphere* atm = sim->getAtmosphere();
    Transform propTrans = attach->getOTransform() * o2a;
    Scalar submergedRatio = Scalar(0);
    Scalar submergedSurfaceArea_ = Scalar(0);
    bool currentInWater = false;
    Scalar currentDepth = ocn ? ocn->GetDepth(propTrans.getOrigin()) : Scalar(-1.0);

    // ================== 基于三角面片的精确表面积计算 ==================
    if (ocn != nullptr && solid_ != nullptr && faceMeshPrecomputed_)
    {
        const Mesh* mesh = solid_->getPhysicsMesh();
        if (mesh != nullptr)
        {
            const size_t numFaces = mesh->faces.size();
            
            // 优化1：预计算变换矩阵，避免在循环中重复计算
            Transform meshTrans = propTrans;
            const glm::mat4 meshMatrix = glMatrixFromTransform(meshTrans);

            // 并行快速检查
            bool fullySubmerged = true;
            bool hasPartialSubmersion = false;
            
            #pragma omp parallel for reduction(&&:fullySubmerged) reduction(||:hasPartialSubmersion)
            for (int i = 0; i < static_cast<int>(numFaces); ++i)
            {
                const glm::vec3 p1gl = mesh->getVertexPos(i, 0);
                const glm::vec3 p2gl = mesh->getVertexPos(i, 1);
                const glm::vec3 p3gl = mesh->getVertexPos(i, 2);
                
                const glm::vec3 p1 = glm::vec3(meshMatrix * glm::vec4(p1gl, 1.f));
                const glm::vec3 p2 = glm::vec3(meshMatrix * glm::vec4(p2gl, 1.f));
                const glm::vec3 p3 = glm::vec3(meshMatrix * glm::vec4(p3gl, 1.f));
                
                const GLfloat depth1 = ocn->GetDepth(p1);
                const GLfloat depth2 = ocn->GetDepth(p2);
                const GLfloat depth3 = ocn->GetDepth(p3);
                
                int submergedCount = 0;
                if (depth1 >= 0.f) submergedCount++;
                if (depth2 >= 0.f) submergedCount++;
                if (depth3 >= 0.f) submergedCount++;
                
                if (submergedCount < 3) fullySubmerged = false;
                if (submergedCount > 0 && submergedCount < 3) hasPartialSubmersion = true;
            }
            
            if (fullySubmerged)
            {
                submergedRatio = Scalar(1);
                currentInWater = true;
            }
            else if (!hasPartialSubmersion)
            {
                submergedRatio = Scalar(0);
                currentInWater = false;
            }
            else
            {
                // 并行精确计算浸没面积
                Scalar submergedSurfaceArea = Scalar(0);
                
                #pragma omp parallel for reduction(+:submergedSurfaceArea)
                for (int i = 0; i < static_cast<int>(numFaces); ++i)
                {
                    const glm::vec3 p1gl = mesh->getVertexPos(i, 0);
                    const glm::vec3 p2gl = mesh->getVertexPos(i, 1);
                    const glm::vec3 p3gl = mesh->getVertexPos(i, 2);
                    
                    const glm::vec3 p1 = glm::vec3(meshMatrix * glm::vec4(p1gl, 1.f));
                    const glm::vec3 p2 = glm::vec3(meshMatrix * glm::vec4(p2gl, 1.f));
                    const glm::vec3 p3 = glm::vec3(meshMatrix * glm::vec4(p3gl, 1.f));
                    
                    const GLfloat depth1 = ocn->GetDepth(p1);
                    const GLfloat depth2 = ocn->GetDepth(p2);
                    const GLfloat depth3 = ocn->GetDepth(p3);
                    
                    if (depth1 < 0.f && depth2 < 0.f && depth3 < 0.f)
                        continue;
                    
                    const Scalar triangleSubmergedArea = calculateTriangleSubmergedArea(
                        p1, p2, p3, depth1, depth2, depth3, triangleAreas_[i]);
                    
                    submergedSurfaceArea += triangleSubmergedArea;
                }
                
                if (totalSurfaceArea_ > 1e-9f)
                {
                    submergedRatio = submergedSurfaceArea / totalSurfaceArea_;
                    submergedRatio = btClamped(submergedRatio, Scalar(0), Scalar(1));
                    submergedSurfaceArea_ = submergedSurfaceArea;
                }
                
                currentInWater = submergedRatio > Scalar(0.5);
            }
        }
        else
        {
            // 没有网格时，使用简单的点检测
            currentInWater = ocn->IsInsideFluid(propTrans.getOrigin());
            submergedRatio = currentInWater ? Scalar(1) : Scalar(0);
        }
    }
    else
    {
        // 没有海洋环境时，默认在空气中
        currentInWater = false;
        submergedRatio = Scalar(0);
    }

    // 更新当前状态
    currentInWater_ = currentInWater;
    submergedRatioRaw_ = submergedRatio;

    // ── 新增 Step1：追踪运动方向 ──
    // GetDepth 返回正值表示在水面以下，负值表示在水面以上
    
    // 增加容差判断避免状态震荡。每个螺旋桨独立维护上一帧深度，避免多桨串扰。
    if (!depthInitialized_)
    {
        prevDepth_ = currentDepth;
        depthInitialized_ = true;
    }
    else if (currentDepth < prevDepth_ - 1e-3) {
        isExiting_ = true;   // 深度减小 → 向上运动 → 出水
    } else if (currentDepth > prevDepth_ + 1e-3) {
        isExiting_ = false;  // 深度增大 → 向下运动 → 入水
    }
    // 相等时（处于盲区），自动继承和保持上一帧的 isExiting_ 状态

    prevDepth_  = currentDepth;

    //================== 一阶滤波简化版 ==================
    const Scalar submersionAlpha = firstOrderAlpha(dt, submersionTau_);
    if (!submergedRatioInitialized_ || ocn == nullptr)
    {
        submergedRatioFiltered_ = submergedRatio;
        submergedRatioInitialized_ = true;
    }
    else
    {
        submergedRatioFiltered_ += submersionAlpha * (submergedRatio - submergedRatioFiltered_);
    }

    // Keep the inactive air model from spinning up to full water-mode command while submerged.
    // Otherwise its hidden stored RPM produces a large thrust spike when mixed in at emergence.
    Scalar propellerSetpoint = normalized_
        ? btClamped(setpoint_, Scalar(-1), Scalar(1))
        : btClamped(setpoint_ / thruster_->getSetpointLimit(), Scalar(-1), Scalar(1));
    const Scalar airCommandLimit =
        airPreviewLimit_ + (Scalar(1) - airPreviewLimit_) * (Scalar(1) - submergedRatioFiltered_);
    propeller_->setSetpoint(btClamped(propellerSetpoint, -airCommandLimit, airCommandLimit));

    // ================== 物理精确的推力和力矩计算 ==================
    thruster_->Update(dt);
    propeller_->Update(dt);

    const Scalar thrusterThrust = thruster_->getThrust();                                
    const Scalar thrusterTorque = thruster_->getTorque();
    const Scalar propellerThrust = propeller_->getThrust();
    const Scalar propellerTorque = propeller_->getTorque();

    thrusterThrust_ = thrusterThrust;
    propellerThrust_ = propellerThrust;

    // ================== 直接用浸没比例作为混合系数 ==================
    // 保留这个基线策略，便于和下面的气室间接表示做对照。
    // thrust_ = submergedRatioFiltered_ * thrusterThrust + (Scalar(1.0) - submergedRatioFiltered_) * propellerThrust;

    //================== 气室间接表示 ==================
    const Scalar rho_water = ocn ? ocn->getLiquid().density : 1000.0;
    const Scalar rho_air   = atm ? atm->getGas().density   : 1.225;
    const Scalar densityRatio = rho_water / rho_air;
    const Scalar R_prop = diameter_ * Scalar(0.5);          // 螺旋桨半径

    Scalar rho_eff_target = rho_water;

    if (submergedRatioFiltered_ <= Scalar(0.05)) 
    {
        rho_eff_target = rho_air;
    }
    else if (submergedRatioFiltered_ < Scalar(0.95))
    {
        if (isExiting_) {
            const Scalar omega = btFabs(thruster_->getOmega());
            Scalar d_vent = std::max(currentDepth, Scalar(1e-3));
            
            // Froude 数计算 (Fr = V_tip / V_wave)
            const Scalar Fr = (omega * R_prop) /
                              std::sqrt(Scalar(9.81) * d_vent);
                              
            // 经验通气系数：将 Fr 数映射为气室深度比例 (0~0.8)
            Scalar ventSigma = btClamped(Fr * Scalar(0.1), Scalar(0.0), Scalar(0.8));
            rho_eff_target = rho_water * (Scalar(1.0) - ventSigma)
                   + rho_air * ventSigma;
        } else {
             rho_eff_target = rho_water; 
        }
    }
    else 
    {
        rho_eff_target = rho_water;
    }
    
    // 对目标有效密度低通滤波，模拟气穴形成和消散的滞后。
    const Scalar rhoAlpha = firstOrderAlpha(dt, rhoTau_);
    rho_eff_ += rhoAlpha * (rho_eff_target - rho_eff_);
    
    rho_ratio_corrected_ = rho_eff_ / rho_air;
    
    effectiveRatio_ = std::min(
        submergedRatioFiltered_ * rho_ratio_corrected_ / densityRatio, Scalar(1.0));

    Scalar raw_thrust = effectiveRatio_ * thrusterThrust
            + (Scalar(1.0) - effectiveRatio_) * propellerThrust;
    raw_thrust_ = raw_thrust;
    
    // 基于功率平衡的扭矩混合
    const Scalar omega_water = thruster_->getOmega();
    const Scalar omega_air = propeller_->getOmega();
    const Scalar blendedOmega = effectiveRatio_ * omega_water + (1.0 - effectiveRatio_) * omega_air;
    
    const Scalar torqueScale = (blendedOmega > Scalar(1e-6)) ? 
        ((effectiveRatio_ * thrusterTorque * omega_water) + 
         ((1.0 - effectiveRatio_) * propellerTorque * omega_air)) / blendedOmega : 0.0;
    
    const Scalar rawTorque = torqueScale * (RH_ ? Scalar(1) : Scalar(-1));

    if (!outputInitialized_)
    {
        thrust_ = raw_thrust;
        torque_ = rawTorque;
        omega_ = blendedOmega;
        outputInitialized_ = true;
    }
    else
    {
        const Scalar thrustAlpha = firstOrderAlpha(dt, thrustTau_);
        const Scalar torqueAlpha = firstOrderAlpha(dt, torqueTau_);
        const Scalar omegaAlpha = firstOrderAlpha(dt, omegaTau_);
        Scalar filteredThrust = thrust_ + thrustAlpha * (raw_thrust - thrust_);
        const Scalar thrustDelta = filteredThrust - thrust_;
        if (thrustDelta < Scalar(0))
        {
            filteredThrust = std::max(filteredThrust, thrust_ - thrustSlewDownRate_ * dt);
        }
        else
        {
            filteredThrust = std::min(filteredThrust, thrust_ + thrustSlewUpRate_ * dt);
        }
        thrust_ = filteredThrust;
        torque_ += torqueAlpha * (rawTorque - torque_);
        omega_ += omegaAlpha * (blendedOmega - omega_);
    }

    // Debug aid for cross-domain validation. Uncomment when terminal inspection is needed.
    // const bool inTransition =
    //     (submergedRatio > Scalar(0.001) && submergedRatio < Scalar(0.999)) ||
    //     (submergedRatioFiltered_ > Scalar(0.001) && submergedRatioFiltered_ < Scalar(0.999));
    // if (inTransition && btFabs(setpoint_) > Scalar(1e-6))
    // {
    //     std::cout << "[HYBRID VERIFY] " << getName()
    //               << " depth=" << currentDepth
    //               << " exiting=" << (isExiting_ ? 1 : 0)
    //               << " sub=" << submergedRatio
    //               << " sub_f=" << submergedRatioFiltered_
    //               << " rho_eff=" << rho_eff_
    //               << " eff=" << effectiveRatio_
    //               << " T_water=" << thrusterThrust
    //               << " T_air=" << propellerThrust
    //               << " T_final=" << thrust_
    //               << " torque=" << torque_
    //               << std::endl;
    // }

    // 施加推力和力矩
    if (thrust_ != Scalar(0) || torque_ != Scalar(0))
    {
        const Vector3 thrustV(forceDirectionSign_ * thrust_, 0, 0);
        const Vector3 torqueV(forceDirectionSign_ * torque_, 0, 0);
        const Transform solidTrans = attach->getCGTransform();
        attach->ApplyCentralForce(propTrans.getBasis() * thrustV);
        attach->ApplyTorque((propTrans.getOrigin() - solidTrans.getOrigin()).cross(propTrans.getBasis() * thrustV));
        attach->ApplyTorque(propTrans.getBasis() * torqueV);
    }
}


std::vector<Renderable> HybridPropellerManager::Render()
{
    Transform propTrans = Transform::getIdentity();
    if (attach != nullptr)
        propTrans = attach->getOTransform() * o2a;
    else
        return LinkActuator::Render();

    // 获取当前浸没比例
    Scalar immersionRatio = thrust_ ? (thruster_->getThrust() / thrust_) : 0.0;
    
    // 基于浸没比例旋转螺旋桨
    Scalar waterAngle = thruster_->getAngle();
    Scalar airAngle = propeller_->getAngle();
    Scalar blendedAngle = immersionRatio * waterAngle + (1.0 - immersionRatio) * airAngle;
    propTrans *= Transform(Quaternion(0, 0, blendedAngle), Vector3(0, 0, 0));

    // 添加可渲染对象
    std::vector<Renderable> items;
    items.reserve(2); // 预分配空间
    
    Renderable item;
    item.type = RenderableType::SOLID;
    item.materialName = solid_->getMaterial().name;
    item.objectId = solid_->getGraphicalObject();
    if (RH_) {
        item.lookId = lookIdRH_; // 右旋螺旋桨使用红色外观
    } else {
        item.lookId = lookIdLH_; // 左旋螺旋桨使用蓝色外观
    }
    item.model = glMatrixFromTransform(propTrans);
    items.push_back(item);

    // 添加推力可视化
    Renderable thrustIndicator;
    thrustIndicator.type = RenderableType::ACTUATOR_LINES;
    thrustIndicator.model = item.model;
    thrustIndicator.points.reserve(2); // 预分配
    thrustIndicator.points.push_back(glm::vec3(0, 0, 0));
    thrustIndicator.points.push_back(glm::vec3(0.1f * thrust_, 0, 0));
    
    // 使用 cor 成员替代 color
    const Scalar blue = immersionRatio;
    const Scalar red = 1.0 - immersionRatio;
    thrustIndicator.cor = glm::vec4(red, 0, blue, 1);
    items.push_back(thrustIndicator);
    
    return items;
}

void HybridPropellerManager::WatchdogTimeout()
{
    setSetpoint(Scalar(0));
}

void HybridPropellerManager::AttachToSolid(SolidEntity* solid, const Transform& tf)
{
    LinkActuator::AttachToSolid(solid, tf);
    thruster_->AttachToSolid(solid, tf);
    propeller_->AttachToSolid(solid, tf);
}

bool HybridPropellerManager::getCurrentInWater() const
{
    return currentInWater_;
}

} // namespace sf
