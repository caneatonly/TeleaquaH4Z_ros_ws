/*
    DynamicsLogger.h
    Data logging utility for Teleh4z dynamics validation experiment.

    Records robot dynamics parameters to CSV files for later analysis
    and comparison with real robot data.
*/

#ifndef __DynamicsLogger__
#define __DynamicsLogger__

#include <string>
#include <fstream>
#include <vector>
#include "SeaConditionConfig.h"

// Single data point containing all dynamics parameters
struct DynamicsDataPoint {
    double timestamp;

    // Position (world frame, meters)
    double pos_x, pos_y, pos_z;

    // Orientation (Euler angles, radians)
    double roll, pitch, yaw;

    // Linear velocity (world frame, m/s)
    double lin_vx, lin_vy, lin_vz;

    // Angular velocity (body frame, rad/s)
    double ang_vx, ang_vy, ang_vz;

    // Linear acceleration (world frame, m/s^2)
    double lin_ax, lin_ay, lin_az;

    // Angular acceleration (body frame, rad/s^2)
    double ang_ax, ang_ay, ang_az;

    // Buoyancy force and torque (N, Nm)
    double buoy_fx, buoy_fy, buoy_fz;
    double buoy_tx, buoy_ty, buoy_tz;

    // Drag force and torque (N, Nm) - total drag (quadratic + linear)
    double drag_fx, drag_fy, drag_fz;
    double drag_tx, drag_ty, drag_tz;

    // Hydrodynamic state
    double wetted_surface;      // m^2
    double submerged_volume;    // m^3
    double wave_height_at_pos;  // meters

    // Fluid velocity at position (m/s)
    double fluid_vx, fluid_vy, fluid_vz;

    // Arm joint angles (radians)
    double arm_left_angle;
    double arm_right_angle;

    // Environment state
    bool in_water;
};

class DynamicsLogger
{
public:
    DynamicsLogger(const std::string& outputDir,
                   const SeaConditionConfig& config);
    ~DynamicsLogger();

    // Log a single data point
    void logDataPoint(const DynamicsDataPoint& data);

    // Write CSV header (called automatically on first data point)
    void writeHeader();

    // Finalize and close the file
    void finalize();

    // Get output file path
    std::string getOutputFilePath() const { return outputFilePath_; }

    // Check if file is open
    bool isOpen() const { return outputFile_.is_open(); }

    // Get data point count
    int getDataPointCount() const { return dataPointCount_; }

private:
    std::string outputDir_;
    SeaConditionConfig config_;
    std::string outputFilePath_;

    std::ofstream outputFile_;
    bool headerWritten_;
    int dataPointCount_;

    // Generate filename based on configuration
    std::string generateFileName() const;

    // Format double with fixed precision
    std::string formatDouble(double value, int precision = 6) const;
};

#endif
