#pragma once

#include "common/random_matrix.hpp"
#include "sensors/sensor.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <vector>

struct GPSSensorMsg {
    double t_J2000_s                                             = 0.0;
    Eigen::Vector3d r_sc_ecef_m                                  = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_sc_ecef_m_s                                = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 6, 6, Eigen::RowMajor> covariance_ecef = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero();
    bool isValid                                                 = false;
};

/*
 * @brief GPS sensor class.
 * This class represents a GPS sensor mounted on the spacecraft.
 * Contains:
 * - GPS sensor configuration including rate, accuracy, and random seed
 * - Methods to measure position and velocity in ECI frame
 * - Noise generation for realistic sensor measurements TODO: Implement more advanced noise and bias generation using MEO
 * constellation (simple propagation)
 */

class GPSSensor : public Sensor {
  public:
    struct GPSConfig : Sensor::SensorConfig {
        double rate_Hz              = 0.0;
        double radialAccuracy_m     = 0.0;
        double inTrackAccuracy_m    = 0.0;
        double crossTrackAccuracy_m = 0.0;
        std::uint64_t randomSeed    = 1;

        GPSConfig() { sensor_ = E_SENSOR_EVENT_SENSOR::E_GPS; }
    };
    using Config = GPSConfig;

    GPSSensor(const GPSConfig& config, const std::vector<SensorEvent>& events);

    double rate_hz() const { return config_.rate_Hz; }

    GPSSensorMsg measure(const Eigen::Vector3d& position_eci_m, const Eigen::Vector3d& velocity_eci_m_s, double t_J2000_s,
                         double simulationTime_s);

  private:
    GPSConfig config_;
    Eigen::Matrix<double, 6, 1> noise_{};
    RandomMatrix<double, 6, 1> noise_matrix_;
};
