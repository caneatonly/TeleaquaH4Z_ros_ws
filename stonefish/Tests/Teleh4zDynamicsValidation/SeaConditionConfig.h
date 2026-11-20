/*
    SeaConditionConfig.h
    Sea condition configuration for Teleh4z dynamics validation experiment.

    Defines wave height, current velocity, and other environmental parameters
    for systematic testing of free-floating dynamics.
*/

#ifndef __SeaConditionConfig__
#define __SeaConditionConfig__

#include <string>
#include <cmath>

struct SeaConditionConfig
{
    // Wave parameters
    double waveHeight;        // meters (0.0, 0.2, 0.5, 1.0)

    // Current parameters (uniform velocity field)
    double currentVelocity;   // m/s (0.0, 0.1, 0.3, 0.5)
    double currentDirection;  // radians (0 = +X direction)

    // Water properties
    double waterTemperature;  // Celsius
    double waterDensity;      // kg/m^3 (default 1025 for seawater)

    // Trial configuration
    int trialNumber;
    double duration;          // seconds

    // Sampling configuration
    double samplingRate;      // Hz (default 20)

    // Default constructor
    SeaConditionConfig()
        : waveHeight(0.0)
        , currentVelocity(0.0)
        , currentDirection(0.0)
        , waterTemperature(20.0)
        , waterDensity(1025.0)
        , trialNumber(1)
        , duration(60.0)
        , samplingRate(20.0)
    {}

    // Full constructor
    SeaConditionConfig(double waveH, double currVel, double currDir,
                       double temp, double density, int trial, double dur, double sampleRate = 20.0)
        : waveHeight(waveH)
        , currentVelocity(currVel)
        , currentDirection(currDir)
        , waterTemperature(temp)
        , waterDensity(density)
        , trialNumber(trial)
        , duration(dur)
        , samplingRate(sampleRate)
    {}

    // Generate condition tag for file naming
    std::string getConditionTag() const {
        return "wave" + std::to_string(static_cast<int>(waveHeight * 10)) +
               "_curr" + std::to_string(static_cast<int>(currentVelocity * 10));
    }

    // Get description string
    std::string getDescription() const {
        std::string desc;
        if (waveHeight < 0.01) desc = "CalmWater";
        else if (waveHeight < 0.3) desc = "LightWaves";
        else if (waveHeight < 0.7) desc = "ModerateWaves";
        else desc = "HeavyWaves";

        if (currentVelocity > 0.01) {
            desc += "_Current" + std::to_string(static_cast<int>(currentVelocity * 10));
        }
        return desc;
    }

    // ===== Preset configurations (Standard 4 levels) =====

    // Level 1: Calm water - no waves, no current
    static SeaConditionConfig CalmWater(int trial = 1, double dur = 60.0) {
        return SeaConditionConfig(0.0, 0.0, 0.0, 20.0, 1025.0, trial, dur, 20.0);
    }

    // Level 2: Light waves with slow current
    static SeaConditionConfig LightWaves(int trial = 1, double dur = 60.0) {
        return SeaConditionConfig(0.2, 0.1, 0.0, 20.0, 1025.0, trial, dur, 20.0);
    }

    // Level 3: Moderate waves with noticeable current
    static SeaConditionConfig ModerateWaves(int trial = 1, double dur = 60.0) {
        return SeaConditionConfig(0.5, 0.3, 0.0, 20.0, 1025.0, trial, dur, 20.0);
    }

    // Level 4: Heavy waves with strong current
    static SeaConditionConfig HeavyWaves(int trial = 1, double dur = 60.0) {
        return SeaConditionConfig(1.0, 0.5, 0.0, 20.0, 1025.0, trial, dur, 20.0);
    }

    // Custom configuration with specified wave and current
    static SeaConditionConfig Custom(double waveH, double currVel,
                                     int trial = 1, double dur = 60.0) {
        return SeaConditionConfig(waveH, currVel, 0.0, 20.0, 1025.0, trial, dur, 20.0);
    }

    // Get current velocity components
    double getCurrentVx() const {
        return currentVelocity * std::cos(currentDirection);
    }

    double getCurrentVy() const {
        return currentVelocity * std::sin(currentDirection);
    }
};

#endif
