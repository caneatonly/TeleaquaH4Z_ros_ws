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
//  Propeller.cpp
//  Stonefish
//
//  Created by Patryk Cieslak on 06/05/2019.
//  Copyright (c) 2019-2025 Patryk Cieslak. All rights reserved.
//

#include "actuators/Propeller.h"

#include "core/SimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/GLSLShader.h"
#include "graphics/OpenGLContent.h"
#include "entities/SolidEntity.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace sf
{

namespace
{
Scalar interpolateClamped(const std::vector<Scalar>& x,
                          const std::vector<Scalar>& y,
                          Scalar value)
{
    if (x.empty() || y.empty() || x.size() != y.size())
        return Scalar(0);

    value = std::max(x.front(), std::min(x.back(), value));
    if (value <= x.front())
        return y.front();
    if (value >= x.back())
        return y.back();

    const auto upper = std::upper_bound(x.begin(), x.end(), value);
    const std::size_t i = static_cast<std::size_t>(upper - x.begin());
    const Scalar x0 = x[i - 1];
    const Scalar x1 = x[i];
    const Scalar y0 = y[i - 1];
    const Scalar y1 = y[i];
    return y0 + (value - x0) * (y1 - y0) / (x1 - x0);
}
}

bool AirPropellerCalibration::isValid() const
{
    if (throttle.empty() || throttle.size() != rpm.size()
        || throttle.size() != thrust.size())
        return false;
    if ((!current.empty() && current.size() != throttle.size())
        || (!power.empty() && power.size() != throttle.size()))
        return false;
    if (throttle.front() < Scalar(0) || throttle.back() > Scalar(1))
        return false;

    for (std::size_t i = 1; i < throttle.size(); ++i)
    {
        if (throttle[i] <= throttle[i - 1] || rpm[i] <= rpm[i - 1])
            return false;
    }
    return true;
}

Scalar AirPropellerCalibration::rpmForThrottle(Scalar normalizedThrottle) const
{
    if (!isValid())
        return Scalar(0);
    const Scalar sign = normalizedThrottle < Scalar(0) ? Scalar(-1) : Scalar(1);
    return sign * interpolateClamped(throttle, rpm, btFabs(normalizedThrottle));
}

Scalar AirPropellerCalibration::thrustForRpm(Scalar rpmMagnitude) const
{
    if (!isValid())
        return Scalar(0);
    return interpolateClamped(rpm, thrust, btFabs(rpmMagnitude));
}

Scalar AirPropellerCalibration::currentForRpm(Scalar rpmMagnitude) const
{
    if (!isValid() || current.empty())
        return Scalar(0);
    return interpolateClamped(rpm, current, btFabs(rpmMagnitude));
}

Scalar AirPropellerCalibration::powerForRpm(Scalar rpmMagnitude) const
{
    if (!isValid() || power.empty())
        return Scalar(0);
    return interpolateClamped(rpm, power, btFabs(rpmMagnitude));
}

Propeller::Propeller(std::string uniqueName, std::shared_ptr<SolidEntity> propeller,
                     Scalar diameter, Scalar thrustCoeff, Scalar torqueCoeff,
                     Scalar maxRPM, bool rightHand, bool inverted,
                     std::shared_ptr<const AirPropellerCalibration> calibration)
    : LinkActuator(uniqueName), calibration_(std::move(calibration))
{
    if (calibration_ && !calibration_->isValid())
        throw std::invalid_argument("Propeller air calibration is invalid");
    D = diameter;
    kT0 = thrustCoeff;
    kQ0 = torqueCoeff;
    kp = Scalar(8.0);
    ki = Scalar(3.0);
    iLim = Scalar(2.0);
    RH = rightHand;
    inv = inverted;
    applyForces_ = true;
    omegaLim = maxRPM/Scalar(60) * Scalar(2) * M_PI; //In rad/s

    theta = Scalar(0);
    omega = Scalar(0);
    thrust = Scalar(0);
    torque = Scalar(0);
    current = Scalar(0);
    power = Scalar(0);
    setpoint = Scalar(0);
    iError = Scalar(0);
    
    propeller_ = propeller;
    propeller_->BuildGraphicalObject();
}

ActuatorType Propeller::getType() const
{
    return ActuatorType::PROPELLER;
}

void Propeller::setSetpoint(Scalar s)
{
    if(inv) s *= Scalar(-1);
    setpoint = s < Scalar(-1) ? Scalar(-1) : (s > Scalar(1) ? Scalar(1) : s);
    ResetWatchdog();
}

Scalar Propeller::getSetpoint() const
{
    return inv ? -setpoint : setpoint;
}

Scalar Propeller::getAngle() const
{
    return theta;
}

Scalar Propeller::getOmega() const
{
    return omega;
}

void Propeller::ForceStop()
{
    setpoint = Scalar(0);
    theta = Scalar(0);
    omega = Scalar(0);
    thrust = Scalar(0);
    torque = Scalar(0);
    current = Scalar(0);
    power = Scalar(0);
    iError = Scalar(0);
    ResetWatchdog();
}

Scalar Propeller::getThrust() const
{
    return thrust;
}

Scalar Propeller::getTorque() const
{
    return torque;
}

Scalar Propeller::getCurrent() const
{
    return current;
}

Scalar Propeller::getPower() const
{
    return power;
}

void Propeller::setApplyForces(bool enabled)
{
    applyForces_ = enabled;
}

bool Propeller::getApplyForces() const
{
    return applyForces_;
}

void Propeller::Update(Scalar dt)
{
    Actuator::Update(dt);

    current = Scalar(0);
    power = Scalar(0);

    // Update rotor velocity. A calibrated propeller uses the measured
    // nonlinear throttle-to-RPM curve; legacy propellers retain the original
    // normalized-setpoint-to-max-RPM behavior.
    const Scalar targetOmega = calibration_
        ? calibration_->rpmForThrottle(setpoint) * Scalar(2) * M_PI / Scalar(60)
        : setpoint * omegaLim;
    Scalar error = targetOmega - omega;
    Scalar motorTorque = kp * error + ki * iError;
    omega += (motorTorque - torque)*dt;
    theta += omega * dt; //Just for animation
    
    //Integrate error
    iError += error * dt;
    iError = iError > iLim ? iLim : (iError < -iLim ? -iLim : iError);
    
    if(attach != NULL)
    {
        //Get transforms
        Transform solidTrans = attach->getCGTransform();
        Transform propTrans = attach->getOTransform() * o2a;
        Vector3 relPos = propTrans.getOrigin() - solidTrans.getOrigin();
        Vector3 velocity = attach->getLinearVelocityInLocalPoint(relPos);
        
        Atmosphere* atm = SimulationApp::getApp()->getSimulationManager()->getAtmosphere();
        
        // 这里的IsInsideFluid函数实际上是判断是否在流体中，空气和海洋都算流体，所以这里判断的是飞行器是否在真空中
        if(atm->IsInsideFluid(propTrans.getOrigin()))
        {
            Scalar n = omega/(Scalar(2) * M_PI);     // 角速度 omega 转成转速 n (转/秒)
            Scalar u = -propTrans.getBasis().getColumn(0).dot(atm->GetFluidVelocity(propTrans.getOrigin()) - velocity);
            Scalar alpha(-0.095/0.8);                // 流体沿螺旋桨轴线方向的相对速度
            Scalar density = atm->getGas().density;
            
            // 数值安全检查
            const Scalar MAX_OMEGA = Scalar(10000);  // 最大角速度限制
            const Scalar MAX_U = Scalar(1000);       // 最大轴向速度限制
            const Scalar MAX_DENSITY = Scalar(10);   // 最大密度限制
            
            // 限制异常值
            if (btFabs(omega) > MAX_OMEGA) {
                //printf("警告: Propeller omega异常 %.6f,限制到 %.6f\n", omega, omega > 0 ? MAX_OMEGA : -MAX_OMEGA);
                omega = omega > 0 ? MAX_OMEGA : -MAX_OMEGA;
                n = omega/(Scalar(2) * M_PI);
            }
            
            if (btFabs(u) > MAX_U) {
                //printf("警告: Propeller u异常 %.6f,限制到 %.6f\n", u, u > 0 ? MAX_U : -MAX_U);
                u = u > 0 ? MAX_U : -MAX_U;
            }
            
            if (density > MAX_DENSITY || density < 0) {
                //printf("警告: Propeller 密度异常 %.6f,设置为1.225\n", density);
                density = Scalar(1.225);  // 标准空气密度
            }
            
            //计算推力前的调试输出
            // printf("[Propeller] 推力计算参数:\n");
            // printf("  omega=%.6f rad/s\n", omega);
            // printf("  n=%.6f Hz\n", n);
            // printf("  u=%.6f m/s\n", u);
            // printf("  density=%.6f kg/m³\n", density);
            // printf("  D=%.6f m\n", D);
            // printf("  kT0=%.6f\n", kT0);
            // printf("  D*kT0*n=%.6f\n", D*kT0*n);
            // printf("  alpha*u=%.6f\n", alpha*u);
            
            // --- 推力计算 ---
            if (calibration_)
            {
                // The supplied bench data is static thrust versus RPM. The
                // sign follows rotor direction, while HybridPropellerManager
                // remains responsible for force-axis direction and blending.
                const Scalar signedRpm = n * Scalar(60);
                const Scalar sign = signedRpm < Scalar(0) ? Scalar(-1) : Scalar(1);
                thrust = sign * calibration_->thrustForRpm(btFabs(signedRpm));
                current = calibration_->currentForRpm(btFabs(signedRpm));
                power = calibration_->powerForRpm(btFabs(signedRpm));
            }
            else
            {
                // Legacy fixed-coefficient model, including its advance-speed
                // correction, remains unchanged when no calibration is given.
                Scalar term1 = density * D*D*D * btFabs(n);
                Scalar term2 = D*kT0*n + alpha*u;

                // 去掉 RH 翻号，让 thrust 始终沿桨轴 +x 为正
                thrust = term1 * term2;
            }
            
            // 最终推力限制
            const Scalar MAX_THRUST = Scalar(1000);
            if (btFabs(thrust) > MAX_THRUST) {
                printf("紧急限制: Propeller 推力从 %.6f 限制到 ", thrust);
                thrust = thrust > 0 ? MAX_THRUST : -MAX_THRUST;
                printf("%.6f\n", thrust);
            }
            
            torque = -kQ0 * density * btFabs(n)*n * D*D*D*D*D;
            
            // 力矩也需要限制
            const Scalar MAX_TORQUE = Scalar(100);
            if (btFabs(torque) > MAX_TORQUE) {
                torque = torque > 0 ? MAX_TORQUE : -MAX_TORQUE;
            }
            
            if (applyForces_)
            {
                Vector3 thrustV(thrust, 0, 0);
                Vector3 torqueV(torque, 0, 0);

                attach->ApplyCentralForce(propTrans.getBasis() * thrustV);
                attach->ApplyTorque((propTrans.getOrigin() - solidTrans.getOrigin()).cross(propTrans.getBasis() * thrustV));
                attach->ApplyTorque(propTrans.getBasis() * torqueV);
            }
        }
    }
}

// 渲染函数
std::vector<Renderable> Propeller::Render()
{
    Transform propTrans = Transform::getIdentity();
    if(attach != nullptr)
        propTrans = attach->getOTransform() * o2a;
    else
        LinkActuator::Render();
    
    //Rotate propeller
    propTrans *= Transform(Quaternion(0, 0, theta), Vector3(0,0,0));
    
    //Add renderable
    std::vector<Renderable> items(0);
    Renderable item;
    item.type = RenderableType::SOLID;
    item.materialName = propeller_->getMaterial().name;
    item.objectId = propeller_->getGraphicalObject();
    item.lookId = dm == DisplayMode::GRAPHICAL ? propeller_->getLook() : -1;
	item.model = glMatrixFromTransform(propTrans);
    items.push_back(item);
    
    item.type = RenderableType::ACTUATOR_LINES;
    item.points.push_back(glm::vec3(0,0,0));
    item.points.push_back(glm::vec3(0.1f*thrust,0,0));
    items.push_back(item);
    
    return items;
}
    
void Propeller::WatchdogTimeout()
{
    setSetpoint(Scalar(0));
}

}
