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
//  Propeller.h
//  Stonefish
//
//  Created by Patryk Cieslak on 06/05/2019.
//  Copyright (c) 2019-2025 Patryk Cieslak. All rights reserved.
//

#ifndef __Stonefish_Propeller__
#define __Stonefish_Propeller__

#include "actuators/LinkActuator.h"

#include <vector>

namespace sf
{
    //! Static air-propeller calibration data at a fixed supply voltage.
    struct AirPropellerCalibration
    {
        // All vectors use matching indices. Throttle is normalized to [0, 1],
        // RPM is positive magnitude, thrust is in N, current in A, and power
        // in W. Current and power may be empty when only thrust is calibrated.
        std::vector<Scalar> throttle;
        std::vector<Scalar> rpm;
        std::vector<Scalar> thrust;
        std::vector<Scalar> current;
        std::vector<Scalar> power;

        bool isValid() const;
        Scalar rpmForThrottle(Scalar normalizedThrottle) const;
        Scalar thrustForRpm(Scalar rpmMagnitude) const;
        Scalar currentForRpm(Scalar rpmMagnitude) const;
        Scalar powerForRpm(Scalar rpmMagnitude) const;
    };

    //! A class representing a propeller working in air, driven by a motor.
    class Propeller : public LinkActuator
    {
    public:
        //! A constructor.
        /*!
         \param uniqueName a name for the thruster
         \param propeller a pointer to a rigid body representing the propeller
         \param diameter the diameter of the propeller [m]
         \param thrustCoeff the thrust coefficient
         \param torqueCoeff the torque coefficient
         \param maxRPM the maximum rotational speed of the motor [rpm]
         \param rightHand a flag to indicate if the propeller is right hand (clockwise rotation)
         \param inverted a flag to indicate if the setpoint is inverted (positive value results in backward force)
        */
        Propeller(std::string uniqueName, std::shared_ptr<SolidEntity> propeller,
                  Scalar diameter, Scalar thrustCoeff, Scalar torqueCoeff,
                  Scalar maxRPM, bool rightHand, bool inverted = false,
                  std::shared_ptr<const AirPropellerCalibration> calibration = nullptr);
        
        //! A method used to update the internal state of the thruster.
        /*!
         \param dt a time step of the simulation [s]
         */
        void Update(Scalar dt);
        
        //! A method implementing the rendering of the thruster.
        std::vector<Renderable> Render();
        
        //! A method setting the new value of the thruster speed setpoint.
        /*!
         \param s the desired speed of the thruster as fraction <0,1>
         */
        void setSetpoint(Scalar s);
        
        //! A method returning the current setpoint.
        Scalar getSetpoint() const;
        
        //! A method returning the generated thrust.
        Scalar getThrust() const;
        
        //! A method returning the induced torque.
        Scalar getTorque() const;

        //! Electrical observables supplied by an optional calibration curve.
        Scalar getCurrent() const;
        Scalar getPower() const;

        //! A method returning the angular position of the propeller [rad]
        Scalar getAngle() const;
        
        //! A method returning the angular velocity of the propeller [rad/s]
        Scalar getOmega() const;

        //! A method that immediately clears setpoint, thrust, torque, and rotor speed.
        void ForceStop();
        
        //! A method enabling or disabling direct force application.
        void setApplyForces(bool enabled);

        //! A method informing if direct force application is enabled.
        bool getApplyForces() const;
        
        //! A method returning the type of the actuator.
        ActuatorType getType() const;
        
     private:
        void WatchdogTimeout() override;

        //Params
        Scalar D;
        Scalar kT0;
        Scalar kQ0;
        Scalar kp;
        Scalar ki;
        Scalar iLim;
        Scalar omegaLim;
        std::shared_ptr<SolidEntity> propeller_;
        std::shared_ptr<const AirPropellerCalibration> calibration_;
        bool RH;
        bool inv;
        bool applyForces_;
        
        //States
        Scalar theta;
        Scalar omega;
        Scalar thrust;
        Scalar torque;
        Scalar current;
        Scalar power;
        Scalar setpoint;
        Scalar iError;
    };
}

#endif
