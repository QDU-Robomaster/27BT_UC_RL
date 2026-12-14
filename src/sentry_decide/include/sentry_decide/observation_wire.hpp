#pragma once
#include <array>
#include "sentry_decide/types.hpp"
namespace sentry_decide {
inline constexpr size_t kObservationDim = 149;
inline constexpr const char* kObservationSchema = "sentry-obs-v11-149";
// seq/stamp are transport metadata; exclude indices 0 and 1 from policy inputs.
std::array<double, kObservationDim> observation_wire(const Observation& o);
}
