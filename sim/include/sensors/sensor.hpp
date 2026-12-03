#pragma once

#include "common/sensor_events.hpp"

#include <Eigen/Dense>

#include <vector>

/*
 * @brief Base class for all simulated sensors.
 * This base sensor class provides the shared interface for all sensors which may be mounted on the spacecraft.
 * Contains:
 * - Sensor common configuration including position, orientation, and type
 * - List of sensor events (passed in constructor)
 * - Methods to check sensor validity and retrieve its position and orientation
 *
 */

class Sensor {
  public:
    struct SensorConfig {
        Eigen::Vector3d position_               = Eigen::Vector3d::Zero();
        Eigen::Matrix3d dcm_sensor_sf_wrt_bf_bf = Eigen::Matrix3d::Identity(); // DCM from sensor frame to body frame
        E_SENSOR_EVENT_SENSOR sensor_           = E_SENSOR_EVENT_SENSOR::E_GPS;
    };

    Sensor(const Sensor::SensorConfig& config, const std::vector<SensorEvent>& events);
    virtual ~Sensor() = default;

    bool is_valid_at(double simulationTime_s) const;

    Eigen::Vector3d get_position() const { return config_.position_; }
    Eigen::Matrix3d get_dcm_sensor_sf_wrt_bf_bf() const { return config_.dcm_sensor_sf_wrt_bf_bf; }

  private:
    const Sensor::SensorConfig& config_;
    std::vector<SensorEvent> events_;
};
