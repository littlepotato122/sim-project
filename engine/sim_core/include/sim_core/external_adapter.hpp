#pragma once

#include "sim_core/entity.hpp"
#include "sim_core/event_bus.hpp"
#include "sim_core/types.hpp"

#include <nlohmann/json.hpp>

namespace sim_core {

struct TelemetryFrame;

// Hook interface for external C2 systems, DIS federates, RPC bridges, or external AI nodes.
class IExternalAdapter {
public:
    virtual ~IExternalAdapter() = default;
    virtual std::string adapter_name() const = 0;

    // Called during Phase 1 of every deterministic tick to inject external entities or commands.
    virtual void poll_inputs(SimTimeUs t_us, EntityManager& entities, EventBus& events) = 0;

    // Called during Phase 6 to publish telemetry frames and milestone events.
    virtual void publish_frame(const TelemetryFrame& frame) = 0;
    virtual void publish_event(const SimEvent& ev) = 0;
};

}  // namespace sim_core
