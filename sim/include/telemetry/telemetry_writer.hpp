#pragma once

namespace aocs::simulation {

struct Simulation;

namespace data {

void publish_telemetry(const Simulation& simulation, bool interactive, bool& hasDrawnTelemetry);

} // namespace data
} // namespace aocs::simulation
