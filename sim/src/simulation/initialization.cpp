#include "simulation/initialization.hpp"

#include "telemetry/file_writer.hpp"

#include <json/reader.h>
#include <json/value.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace aocs::simulation {
namespace {

std::string trim(std::string value) {
    const auto first =
        std::find_if_not(value.begin(), value.end(), [](unsigned char character) { return std::isspace(character); });
    const auto last =
        std::find_if_not(value.rbegin(), value.rend(), [](unsigned char character) { return std::isspace(character); }).base();
    return first < last ? std::string(first, last) : std::string();
}

double parse_scenario_number(const std::map<std::string, std::string>& fields, const char* name) {
    const auto field = fields.find(name);
    if (field == fields.end()) { throw std::invalid_argument(std::string("Scenario event is missing ") + name); }

    std::size_t parsedLength = 0;
    const double value       = std::stod(field->second, &parsedLength);
    if (parsedLength != field->second.size() || !std::isfinite(value)) {
        throw std::invalid_argument(std::string("Scenario event ") + name + " must be a finite number");
    }
    return value;
}

SensorEvent parse_scenario_event(const std::map<std::string, std::string>& fields) {
    const auto requiredField = [&fields](const char* name) -> const std::string& {
        const auto field = fields.find(name);
        if (field == fields.end()) { throw std::invalid_argument(std::string("Scenario event is missing ") + name); }
        return field->second;
    };

    if (requiredField("type") != "sensor_fault") { throw std::invalid_argument("Unsupported scenario event type"); }

    E_SENSOR_EVENT_SENSOR sensor;
    const std::string& sensorName = requiredField("sensor");
    if (sensorName == "gps") {
        sensor = E_SENSOR_EVENT_SENSOR::E_GPS;
    } else if (sensorName == "imu") {
        sensor = E_SENSOR_EVENT_SENSOR::E_IMU;
    } else if (sensorName == "camera") {
        sensor = E_SENSOR_EVENT_SENSOR::E_CAMERA;
    } else {
        throw std::invalid_argument("Scenario sensor must be 'gps', 'imu', or 'camera'");
    }

    E_SENSOR_EVENT_VALID validity;
    const std::string& faultType = requiredField("fault_type");
    if (faultType == "invalid") {
        validity = E_SENSOR_EVENT_VALID::E_INVALID;
    } else if (faultType == "valid") {
        validity = E_SENSOR_EVENT_VALID::E_VALID;
    } else {
        throw std::invalid_argument("Scenario fault_type must be 'invalid' or 'valid'");
    }

    const double startTime_s = parse_scenario_number(fields, "simulation_time");
    const double duration_s  = parse_scenario_number(fields, "duration");
    if (startTime_s < 0.0 || duration_s <= 0.0 || !std::isfinite(startTime_s + duration_s)) {
        throw std::invalid_argument("Scenario event time must be non-negative with positive duration");
    }
    return {sensor, E_SENSOR_EVENT_TYPE::E_FAULT, validity, startTime_s, startTime_s + duration_s};
}

std::vector<SensorEvent> load_scenario_events(const std::string& scenarioName) {
    if (scenarioName.empty() || !std::all_of(scenarioName.begin(), scenarioName.end(), [](unsigned char character) {
            return std::isalnum(character) || character == '_' || character == '-';
        })) {
        throw std::invalid_argument("Scenario name contains invalid characters");
    }

    const std::vector<std::string> paths{"sim/scenarios/" + scenarioName + ".yaml", "scenarios/" + scenarioName + ".yaml",
                                         "../../sim/scenarios/" + scenarioName + ".yaml"};
    std::ifstream scenarioFile;
    for (const std::string& path : paths) {
        scenarioFile.open(path);
        if (scenarioFile) { break; }
        scenarioFile.clear();
    }
    if (!scenarioFile) { throw std::runtime_error("Unable to open scenario " + scenarioName + ".yaml"); }

    bool inEvents            = false;
    std::size_t eventsIndent = 0;
    std::map<std::string, std::string> fields;
    std::vector<SensorEvent> events;
    const auto finishEvent = [&] {
        if (!fields.empty()) {
            events.push_back(parse_scenario_event(fields));
            fields.clear();
        }
    };

    std::string line;
    while (std::getline(scenarioFile, line)) {
        const std::size_t indent = line.find_first_not_of(" \t");
        std::string content      = trim(line);
        if (content.empty() || content.front() == '#') { continue; }

        if (!inEvents) {
            if (content.rfind("events:", 0) == 0) {
                const std::string value = trim(content.substr(std::string("events:").size()));
                if (value.empty()) {
                    inEvents     = true;
                    eventsIndent = indent;
                } else if (value != "[]") {
                    throw std::invalid_argument("Malformed scenario events list");
                }
            }
            continue;
        }
        if (indent <= eventsIndent) {
            finishEvent();
            inEvents = false;
            continue;
        }

        if (content.rfind("- ", 0) == 0) {
            finishEvent();
            content = trim(content.substr(2));
        }

        const std::size_t separator = content.find(':');
        if (separator == std::string::npos) { throw std::invalid_argument("Malformed scenario event entry: " + content); }
        const std::string key     = trim(content.substr(0, separator));
        std::string value         = trim(content.substr(separator + 1));
        const std::size_t comment = value.find(" #");
        if (comment != std::string::npos) { value = trim(value.substr(0, comment)); }
        if (value.size() >= 2 &&
            ((value.front() == '"' && value.back() == '"') || (value.front() == '\'' && value.back() == '\''))) {
            value = value.substr(1, value.size() - 2);
        }
        if (key == "simulation_time" && fields.count(key) != 0) { finishEvent(); }
        fields[key] = value;
    }
    finishEvent();

    return events;
}

Simulation::Config read_configuration(const Json::Value& document) {
    Simulation::Config config;

    const Json::Value simulation = require_member(document, "simulation", "config");
    if (simulation.isMember("scenario_config")) {
        const Json::Value& scenarioName = simulation["scenario_config"];
        if (!scenarioName.isString()) { throw std::invalid_argument("simulation.scenario_config must be a string"); }
        config.sensors.events = load_scenario_events(scenarioName.asString());
    }
    const Json::Value initialConditions       = require_member(simulation, "initial_conditions", "simulation");
    config.initialConditions.position_eci_m   = read_vector3(initialConditions, "r0_sc_eci_m", "simulation.initial_conditions");
    config.initialConditions.velocity_eci_m_s = read_vector3(initialConditions, "v0_sc_eci_m", "simulation.initial_conditions");
    config.initialConditions.epoch_J2000_s =
        read_finite_number(initialConditions, "t_J2000_s", "simulation.initial_conditions");

    config.timing.orbitCount                = read_unsigned(simulation, "orbit_count", "simulation");
    config.timing.trueStateRate_Hz          = read_finite_number(simulation, "true_state_rate_hz", "simulation");
    config.timing.aocsRate_Hz               = read_finite_number(simulation, "aocs_rate_hz", "simulation");
    config.timing.logRate_Hz                = read_finite_number(simulation, "log_rate_hz", "simulation");

    const Json::Value spacecraft            = require_member(document, "spacecraft", "config");
    config.spacecraft.mass_kg               = read_finite_number(spacecraft, "mass_kg", "spacecraft");
    const Json::Value sensors               = require_member(spacecraft, "sensors", "spacecraft");
    const Json::Value gps                   = require_member(sensors, "gps", "spacecraft.sensors");
    config.sensors.gps.rate_Hz              = read_finite_number(gps, "rate_hz", "spacecraft.sensors.gps");
    config.sensors.gps.radialAccuracy_m     = read_finite_number(gps, "radial_accuracy_m", "spacecraft.sensors.gps");
    config.sensors.gps.inTrackAccuracy_m    = read_finite_number(gps, "intrack_accuracy_m", "spacecraft.sensors.gps");
    config.sensors.gps.crossTrackAccuracy_m = read_finite_number(gps, "cross_track_accuracy_m", "spacecraft.sensors.gps");

    const Json::Value environment           = require_member(document, "environment", "config");
    const Json::Value gravity               = require_member(environment, "gravity", "environment");
    const Json::Value model                 = require_member(gravity, "model", "environment.gravity");
    if (!model.isString()) { throw std::invalid_argument("environment.gravity.model must be a string"); }
    if (model.asString() == "point_mass") {
        config.environment.gravityModel = E_GRAVITY_MODEL::E_POINTMASS;
    } else if (model.asString() == "egm2008") {
        config.environment.gravityModel  = E_GRAVITY_MODEL::E_EGM2008;
        config.environment.gravityDegree = read_unsigned(gravity, "degree", "environment.gravity");
        config.environment.gravityOrder  = read_unsigned(gravity, "order", "environment.gravity");
    } else {
        throw std::invalid_argument("environment.gravity.model must be 'point_mass' or 'egm2008'");
    }
    return config;
}

Json::Value load_configuration() {
    std::ifstream configFile("config.json");
    if (!configFile) {
        configFile.clear();
        configFile.open("sim/config.json");
    }
    if (!configFile) { throw std::runtime_error("Unable to open config.json or sim/config.json"); }

    Json::Value document;
    Json::Reader reader;
    if (!reader.parse(configFile, document)) { throw std::invalid_argument(reader.getFormattedErrorMessages()); }
    return document;
}

} // namespace

std::unique_ptr<Simulation> initialize_simulation() {
    try {
        auto simulation        = std::make_unique<Simulation>(read_configuration(load_configuration()));
        simulation->outputFile = std::make_unique<data::FileWriter>("output.tsfile");
        return simulation;
    } catch (const std::exception& error) {
        std::cerr << "Unable to initialize simulation: " << error.what() << '\n';
        return nullptr;
    }
}

} // namespace aocs::simulation
