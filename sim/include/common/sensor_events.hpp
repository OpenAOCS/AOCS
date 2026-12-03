#pragma once

#include <cstdint>

enum class E_SENSOR_EVENT_SENSOR : uint8_t { E_GPS, E_IMU, E_CAMERA };

enum class E_SENSOR_EVENT_VALID : uint8_t { E_VALID, E_INVALID };

enum class E_SENSOR_EVENT_TYPE : uint8_t { E_FAULT };

struct SensorEvent {
    E_SENSOR_EVENT_SENSOR sensor;
    E_SENSOR_EVENT_TYPE type;
    E_SENSOR_EVENT_VALID valid;
    double t_eventStart_sim_s;
    double t_eventEnd_sim_s;
};