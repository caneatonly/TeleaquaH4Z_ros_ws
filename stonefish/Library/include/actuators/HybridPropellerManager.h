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

#ifndef __Stonefish_HybridPropellerManager__
#define __Stonefish_HybridPropellerManager__

#include "actuators/LinkActuator.h"
#include "actuators/Thruster.h"
#include "actuators/Propeller.h"
#include "entities/SolidEntity.h"
#include "entities/forcefields/Atmosphere.h"
#include "entities/forcefields/Ocean.h"
#include "core/GraphicalSimulationApp.h"

namespace sf
{
    class HybridPropellerManager : public LinkActuator
    {
    public:
        // 构造函数
        HybridPropellerManager(std::string uniqueName,
                              std::shared_ptr<SolidEntity> propeller,
                              Scalar diameter,
                              Scalar thrustCoeffAir, Scalar torqueCoeffAir, Scalar maxRPMAir,
                              std::shared_ptr<RotorDynamics> rotorDynamicsWater,
                              std::shared_ptr<ThrustModel> thrustModelWater,
                              Scalar maxSetpointWater,
                              bool rightHand, bool inverted = false, bool normalizedSetpoint = true,
                              bool reverseForceDirection = false,
                              std::shared_ptr<const AirPropellerCalibration> airCalibration = nullptr
                              ); 

        // 控制和状态访问
        void setSetpoint(Scalar s);
        Scalar getSetpoint() const;
        Scalar getAngle() const;
        Scalar getOmega() const;
        Scalar getThrust() const;
        Scalar getTorque() const;
        Vector3 getWorldForceAxis() const;
        bool isPropellerRight() const; 
        bool getCurrentInWater() const;
        void ForceStop();

        // For CSV logging and analysis
        Scalar getRhoEff() const { return rho_eff_; }
        Scalar getRhoRatioCorrected() const { return rho_ratio_corrected_; }
        Scalar getEffectiveRatio() const { return effectiveRatio_; }
        Scalar getRawThrust() const { return raw_thrust_; }
        Scalar getThrusterThrust() const { return thrusterThrust_; }
        Scalar getPropellerThrust() const { return propellerThrust_; }
        Scalar getAirOmega() const { return propeller_ ? propeller_->getOmega() : Scalar(0); }
        Scalar getAirCurrent() const { return propeller_ ? propeller_->getCurrent() : Scalar(0); }
        Scalar getAirPower() const { return propeller_ ? propeller_->getPower() : Scalar(0); }
        Scalar getSubmergedRatioFiltered() const { return submergedRatioFiltered_; }
        Scalar getSubmergedRatioRaw() const { return submergedRatioRaw_; }

        // 核心方法
        void Update(Scalar dt) override;
        std::vector<Renderable> Render() override;
        void WatchdogTimeout() override;
        ActuatorType getType() const override {
            return inWater_ ? ActuatorType::THRUSTER : ActuatorType::PROPELLER;
        }
        void AttachToSolid(sf::SolidEntity* solid, const Transform& tf);

     protected:
        void precomputeMeshAreas();
         /*!
        \param p1, p2, p3 三角形的三个顶点（世界坐标）
        \param depth1, depth2, depth3 三个顶点的水深
        \param originalArea 原始三角形面积
        \return 浸没部分的面积
         */
        Scalar calculateTriangleSubmergedArea(
            const glm::vec3& p1, const glm::vec3& p2, const glm::vec3& p3,
            GLfloat depth1, GLfloat depth2, GLfloat depth3,
            Scalar originalArea) const;
        std::shared_ptr<Thruster> thruster_; // 水下推进器
        std::shared_ptr<Propeller> propeller_; // 空中螺旋桨
        std::shared_ptr<SolidEntity> solid_; // 新增：存储 propeller 参数

        std::shared_ptr<ThrustModel> thrustModelWater_;

        bool inWater_; // 当前是否在水中
        bool RH_; // 是否右旋螺旋桨
        bool inv_; // 是否反转设定点
        bool normalized_; // 是否归一化设定点
        Scalar forceDirectionSign_; // 最终施力轴方向：+1 沿局部 +X，-1 沿局部 -X
        Scalar setpoint_; // 当前设定点
        Scalar thrust_; // 当前推力
        Scalar torque_; // 当前力矩
        Scalar omega_; // 连续混合后的角速度
        Scalar transitionFactor_;   // 过渡因子（0~1）
        bool targetInWater_;        // 目标环境状态
        bool currentInWater_;
        bool faceMeshPrecomputed_;              // 是否已预计算网格
        std::vector<Scalar> triangleAreas_;     // 预计算的三角面片面积
        Scalar totalSurfaceArea_;               // 总表面积
        int lookIdRH_;  // 右旋螺旋桨的外观ID
        int lookIdLH_;  // 左旋螺旋桨的外观ID   

        Scalar diameter_;   // 螺旋桨直径，构造时存储

        Scalar submergedRatioFiltered_ = Scalar(0); // 滤波后的浸没比例
        Scalar submergedRatioRaw_ = Scalar(0); // 未滤波几何浸没比例
        bool submergedRatioInitialized_ = false;
        Scalar prevDepth_ = Scalar(0); // 上一帧螺旋桨中心深度（正=水下，负=水上）
        bool depthInitialized_ = false;
        bool isExiting_ = false; // true = 当前正在出水
        bool outputInitialized_ = false;
        Scalar submersionTau_ = Scalar(0.10);
        Scalar rhoTau_ = Scalar(0.10);
        Scalar thrustTau_ = Scalar(0.001);
        Scalar torqueTau_ = Scalar(0.001);
        Scalar omegaTau_ = Scalar(0.08);
        Scalar thrustSlewDownRate_ = Scalar(1e9); // N/s per propeller; env can enable limiting for experiments
        Scalar thrustSlewUpRate_ = Scalar(1e9);
        Scalar airPreviewLimit_ = Scalar(0.30);

        // Variables for logging and analysis
        Scalar rho_eff_ = Scalar(0);
        Scalar rho_ratio_corrected_ = Scalar(0);
        Scalar effectiveRatio_ = Scalar(0);
        
        Scalar raw_thrust_ = Scalar(0);
        Scalar thrusterThrust_ = Scalar(0);
        Scalar propellerThrust_ = Scalar(0);
    };
}

#endif
