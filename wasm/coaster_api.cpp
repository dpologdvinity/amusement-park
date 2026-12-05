/**
 * @file coaster_api.cpp
 * @brief Implementation of the C ABI (coaster_api.h) over the physics core.
 *
 * One global `Ride` owns the baked track and the simulator that references it (the Simulator
 * keeps a pointer to the Track, so the BakedTrack lives on the heap and never moves). `load`
 * builds a complete new Ride and swaps it in only on success, so a failed load leaves the old
 * ride untouched. Every entry point catches all exceptions: nothing propagates across the
 * boundary, which matters for WebAssembly where an escaping exception would trap the module.
 */
#include "coaster_api.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/sim.hpp"
#include "coaster/track.hpp"
#include "coaster/vec3.hpp"
#include "coaster/zones.hpp"

namespace {

using coaster::BakedTrack;
using coaster::Simulator;

constexpr std::size_t kSampleStride = 10;
constexpr std::size_t kZoneStride = 3;
constexpr std::size_t kHeader = COASTER_SNAP_HEADER;
constexpr std::size_t kCarStride = COASTER_SNAP_CAR_STRIDE;

/// A loaded ride: track, simulator and the flat arrays handed to the caller.
struct Ride {
    std::unique_ptr<BakedTrack> baked;
    std::unique_ptr<Simulator> sim;
    std::vector<double> snapshot;
    std::vector<double> samples;
    std::vector<double> zones;
};

/// The one global ride and the last error message. A function-local static (rather than
/// namespace-scope variables) gives a defined initialization order.
struct Globals {
    std::unique_ptr<Ride> ride;
    std::string error;
    const char *fallback_error = nullptr; ///< Static message if `error` could not be stored.
};

Globals &globals() {
    static Globals instance;
    return instance;
}

/// Fresh simulator at the station start, undispatched.
std::unique_ptr<Simulator> make_sim(const BakedTrack &baked) {
    return std::make_unique<Simulator>(baked.track, baked.train, baked.zones,
                                       coaster::station_start_s(baked));
}

/// Flatten the track samples (s, H, unit tangent, up) into the ABI layout.
std::vector<double> flatten_samples(const BakedTrack &baked) {
    std::vector<double> out;
    out.reserve(baked.track.samples().size() * kSampleStride);
    for (const coaster::TrackSample &sample : baked.track.samples()) {
        const coaster::Vec3 tangent = coaster::normalized(sample.d1);
        for (const double value : {sample.s, sample.pos.x, sample.pos.y, sample.pos.z, tangent.x,
                                   tangent.y, tangent.z, sample.up.x, sample.up.y, sample.up.z}) {
            out.push_back(value);
        }
    }
    return out;
}

std::vector<double> flatten_zones(const BakedTrack &baked) {
    std::vector<double> out;
    out.reserve(baked.zones.size() * kZoneStride);
    for (const coaster::Zone &zone : baked.zones) {
        out.push_back(static_cast<double>(zone.kind));
        out.push_back(zone.s_begin);
        out.push_back(zone.s_end);
    }
    return out;
}

/// Lead car inside a Station zone and (nearly) stationary.
bool at_rest_in_station(const Simulator &sim) {
    const auto station_bit =
        static_cast<std::uint8_t>(1U << static_cast<unsigned>(coaster::ZoneKind::Station));
    return (sim.active_zone_kinds() & station_bit) != 0 &&
           std::abs(sim.state().v) < Simulator::kStillSpeed;
}

/// Rider g-forces, or zeros if they are undefined (zero gravity makes `rider_g` throw).
coaster::RiderG safe_rider_g(const Simulator &sim) {
    try {
        return sim.rider_g();
    } catch (const std::exception &) {
        return coaster::RiderG{0.0, 0.0, 0.0};
    }
}

/// Write the current state into `ride.snapshot`.
void fill_snapshot(Ride &ride) {
    const Simulator &sim = *ride.sim;
    const coaster::TrainState &state = sim.state();
    const int cars = sim.params().cars;
    std::vector<double> &out = ride.snapshot;
    out.assign(kHeader + kCarStride * static_cast<std::size_t>(cars), 0.0);
    const coaster::RiderG rider = safe_rider_g(sim);
    out[COASTER_SNAP_T] = state.t;
    out[COASTER_SNAP_S] = state.s;
    out[COASTER_SNAP_V] = state.v;
    out[COASTER_SNAP_A] = state.a;
    out[COASTER_SNAP_LAP] = state.lap;
    out[COASTER_SNAP_G_VERTICAL] = rider.vertical;
    out[COASTER_SNAP_G_LATERAL] = rider.lateral;
    out[COASTER_SNAP_G_LONGITUDINAL] = rider.longitudinal;
    out[COASTER_SNAP_ACTIVE_ZONE_MASK] = sim.active_zone_kinds();
    out[COASTER_SNAP_AT_REST_IN_STATION] = at_rest_in_station(sim) ? 1.0 : 0.0;
    out[COASTER_SNAP_DISPATCHED] = sim.dispatched() ? 1.0 : 0.0;
    out[COASTER_SNAP_CAR_COUNT] = cars;
    out[COASTER_SNAP_RIDE_COMPLETE] = sim.stopped_in_station() ? 1.0 : 0.0;
    for (int i = 0; i < cars; ++i) {
        const coaster::CarPose pose = sim.car_pose(i);
        const std::size_t base = kHeader + kCarStride * static_cast<std::size_t>(i);
        const std::array<const coaster::Vec3 *, 3> parts{&pose.pos, &pose.tangent, &pose.up};
        std::size_t index = base;
        for (const coaster::Vec3 *part : parts) {
            out[index++] = part->x;
            out[index++] = part->y;
            out[index++] = part->z;
        }
    }
}

/// Record @p message as the last error. Allocation failure while storing it falls back to a
/// static message, so reporting an error never throws.
void record_error(const char *message) noexcept {
    try {
        globals().error = message;
    } catch (...) {
        globals().error.clear();
        globals().error.shrink_to_fit();
        globals().fallback_error = "out of memory while recording an error";
    }
}

/// Run @p body; if it throws anything, record the error and return @p failure. No exception
/// escapes, which matters under WebAssembly where one would trap the module.
template <typename Body, typename Result> Result guard(Body body, Result failure) noexcept {
    try {
        return body();
    } catch (const std::exception &e) {
        record_error(e.what());
    } catch (...) {
        record_error("unknown error");
    }
    return failure;
}

} // namespace

extern "C" {

int coaster_load(const uint8_t *trk, size_t len) {
    return guard(
        [&] {
            if (trk == nullptr && len != 0) {
                throw std::runtime_error("coaster_load: null buffer with nonzero length");
            }
            auto ride = std::make_unique<Ride>();
            ride->baked = std::make_unique<BakedTrack>(
                coaster::parse_baked(std::span<const std::uint8_t>(trk, len)));
            ride->sim = make_sim(*ride->baked);
            ride->samples = flatten_samples(*ride->baked);
            ride->zones = flatten_zones(*ride->baked);
            fill_snapshot(*ride);
            globals().ride = std::move(ride);
            return 0;
        },
        1);
}

const char *coaster_last_error(void) {
    const Globals &state = globals();
    return state.error.empty() && state.fallback_error != nullptr ? state.fallback_error
                                                                  : state.error.c_str();
}

void coaster_reset(void) {
    guard(
        [] {
            if (globals().ride) {
                globals().ride->sim = make_sim(*globals().ride->baked);
            }
            return 0;
        },
        0);
}

int coaster_dispatch(void) {
    return guard(
        [] {
            if (!globals().ride) {
                return 0;
            }
            Simulator &sim = *globals().ride->sim;
            if (sim.dispatched() || sim.stopped_in_station() || !at_rest_in_station(sim)) {
                return 0;
            }
            sim.dispatch();
            return 1;
        },
        0);
}

int coaster_step(int n) {
    return guard(
        [n] {
            if (!globals().ride) {
                throw std::runtime_error("coaster_step: no ride loaded");
            }
            if (n > 0) {
                globals().ride->sim->step_n(n);
            }
            return 0;
        },
        1);
}

const double *coaster_snapshot(void) {
    return guard(
        []() -> const double * {
            if (!globals().ride) {
                return nullptr;
            }
            fill_snapshot(*globals().ride);
            return globals().ride->snapshot.data();
        },
        static_cast<const double *>(nullptr));
}

int coaster_snapshot_len(void) {
    return globals().ride ? static_cast<int>(globals().ride->snapshot.size()) : 0;
}

int coaster_track_sample_count(void) {
    return globals().ride ? static_cast<int>(globals().ride->samples.size() / kSampleStride) : 0;
}

const double *coaster_track_samples(void) {
    return globals().ride ? globals().ride->samples.data() : nullptr;
}

int coaster_zone_count(void) {
    return globals().ride ? static_cast<int>(globals().ride->zones.size() / kZoneStride) : 0;
}

const double *coaster_zones(void) {
    return globals().ride ? globals().ride->zones.data() : nullptr;
}

double coaster_track_length(void) {
    return globals().ride ? globals().ride->baked->track.length() : 0.0;
}

double coaster_heartline_height(void) { return coaster::kHeartlineHeight; }

} // extern "C"
