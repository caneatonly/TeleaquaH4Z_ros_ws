/*
    DynamicsLogger.cpp
    Implementation of data logging utility for Teleh4z dynamics validation.
*/

#include "DynamicsLogger.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <filesystem>

DynamicsLogger::DynamicsLogger(const std::string& outputDir,
                               const SeaConditionConfig& config)
    : outputDir_(outputDir)
    , config_(config)
    , headerWritten_(false)
    , dataPointCount_(0)
{
    // Create output directory if it doesn't exist
    std::filesystem::create_directories(outputDir_);

    // Generate filename and open file
    outputFilePath_ = generateFileName();
    outputFile_.open(outputFilePath_);

    if (!outputFile_.is_open()) {
        std::cerr << "[DynamicsLogger] ERROR: Failed to open file: " << outputFilePath_ << std::endl;
    } else {
        std::cout << "[DynamicsLogger] Opened file: " << outputFilePath_ << std::endl;
    }
}

DynamicsLogger::~DynamicsLogger()
{
    if (outputFile_.is_open()) {
        finalize();
    }
}

std::string DynamicsLogger::generateFileName() const
{
    // Format: dynamics_wave0_curr0_trial1.csv
    std::ostringstream oss;
    oss << outputDir_ << "/dynamics_"
        << config_.getConditionTag()
        << "_trial" << config_.trialNumber
        << ".csv";
    return oss.str();
}

std::string DynamicsLogger::formatDouble(double value, int precision) const
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

void DynamicsLogger::writeHeader()
{
    if (headerWritten_) return;

    outputFile_ << "# Teleh4z Dynamics Validation Data\n";
    outputFile_ << "# Condition: " << config_.getDescription() << "\n";
    outputFile_ << "# Wave Height: " << config_.waveHeight << " m\n";
    outputFile_ << "# Current Velocity: " << config_.currentVelocity << " m/s\n";
    outputFile_ << "# Trial Number: " << config_.trialNumber << "\n";
    outputFile_ << "# Sampling Rate: " << config_.samplingRate << " Hz\n";
    outputFile_ << "# Duration: " << config_.duration << " s\n";
    outputFile_ << "#\n";

    // CSV header
    outputFile_ << "timestamp,"
                << "pos_x,pos_y,pos_z,"
                << "roll,pitch,yaw,"
                << "lin_vx,lin_vy,lin_vz,"
                << "ang_vx,ang_vy,ang_vz,"
                << "lin_ax,lin_ay,lin_az,"
                << "ang_ax,ang_ay,ang_az,"
                << "buoy_fx,buoy_fy,buoy_fz,"
                << "buoy_tx,buoy_ty,buoy_tz,"
                << "drag_fx,drag_fy,drag_fz,"
                << "drag_tx,drag_ty,drag_tz,"
                << "wetted_surface,submerged_volume,wave_height,"
                << "fluid_vx,fluid_vy,fluid_vz,"
                << "arm_left,arm_right,"
                << "in_water"
                << "\n";

    headerWritten_ = true;
}

void DynamicsLogger::logDataPoint(const DynamicsDataPoint& data)
{
    if (!outputFile_.is_open()) return;

    // Write header on first data point
    if (!headerWritten_) {
        writeHeader();
    }

    // Write data row
    outputFile_ << std::fixed << std::setprecision(6);

    outputFile_ << data.timestamp << ",";

    // Position
    outputFile_ << data.pos_x << "," << data.pos_y << "," << data.pos_z << ",";

    // Orientation
    outputFile_ << data.roll << "," << data.pitch << "," << data.yaw << ",";

    // Linear velocity
    outputFile_ << data.lin_vx << "," << data.lin_vy << "," << data.lin_vz << ",";

    // Angular velocity
    outputFile_ << data.ang_vx << "," << data.ang_vy << "," << data.ang_vz << ",";

    // Linear acceleration
    outputFile_ << data.lin_ax << "," << data.lin_ay << "," << data.lin_az << ",";

    // Angular acceleration
    outputFile_ << data.ang_ax << "," << data.ang_ay << "," << data.ang_az << ",";

    // Buoyancy force
    outputFile_ << data.buoy_fx << "," << data.buoy_fy << "," << data.buoy_fz << ",";

    // Buoyancy torque
    outputFile_ << data.buoy_tx << "," << data.buoy_ty << "," << data.buoy_tz << ",";

    // Drag force
    outputFile_ << data.drag_fx << "," << data.drag_fy << "," << data.drag_fz << ",";

    // Drag torque
    outputFile_ << data.drag_tx << "," << data.drag_ty << "," << data.drag_tz << ",";

    // Hydrodynamic state
    outputFile_ << data.wetted_surface << "," << data.submerged_volume << "," << data.wave_height_at_pos << ",";

    // Fluid velocity
    outputFile_ << data.fluid_vx << "," << data.fluid_vy << "," << data.fluid_vz << ",";

    // Arm angles
    outputFile_ << data.arm_left_angle << "," << data.arm_right_angle << ",";

    // In water flag
    outputFile_ << (data.in_water ? 1 : 0);

    outputFile_ << "\n";

    dataPointCount_++;

    // Flush periodically (every 100 points)
    if (dataPointCount_ % 100 == 0) {
        outputFile_.flush();
    }
}

void DynamicsLogger::finalize()
{
    if (!outputFile_.is_open()) return;

    outputFile_.flush();
    outputFile_.close();

    std::cout << "[DynamicsLogger] Closed file: " << outputFilePath_ << std::endl;
    std::cout << "[DynamicsLogger] Total data points: " << dataPointCount_ << std::endl;
}
