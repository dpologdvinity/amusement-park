/**
 * @file coaster_api.h
 * @brief Plain-C ABI over the physics core: one global ride, driven by a browser through
 *        WebAssembly (Emscripten) and by native tests.
 *
 * Rules of the boundary:
 *  - There is one global simulator instance. No C++ exception crosses the boundary; failures
 *    are reported through return codes and `coaster_last_error()`.
 *  - Before a successful `coaster_load`, every call is a safe no-op returning 0 or NULL, except
 *    `coaster_step`, which fails (nonzero) so a caller that steps nothing is told.
 *    A failed `coaster_load` keeps the previously loaded ride, if any.
 *  - Pointers returned by the `coaster_snapshot`, `coaster_track_samples` and `coaster_zones`
 *    calls point into memory owned by the ABI. Track-sample and zone pointers stay valid until
 *    the next successful `coaster_load`. The snapshot pointer stays valid until the next
 *    `coaster_snapshot` call or the next successful `coaster_load`, whichever comes first (a
 *    load destroys the old ride and its snapshot buffer). A failed load changes none of them.
 *  - All lengths are in metres, times in seconds, speeds in m/s, with x = east, y = north,
 *    z = up. Physics runs in fixed steps of 0.001 s (`Simulator::kDt`).
 *
 * Snapshot layout (doubles, `coaster_snapshot_len()` of them, `COASTER_SNAP_HEADER + 9 * cars`):
 *   [0] t, [1] s, [2] v, [3] a, [4] lap, [5] g_vertical, [6] g_lateral, [7] g_longitudinal,
 *   [8] active_zone_mask (bit `kind` set for each force zone acting on the train; Station = 4),
 *   [9] at_rest_in_station (0/1: lead car in a Station zone and |v| < Simulator::kStillSpeed),
 *   [10] dispatched (0/1), [11] car_count,
 *   [12] ride_complete (0/1: at rest in the station after a full lap from dispatch),
 *   then car i (0 = lead) at `COASTER_SNAP_HEADER + 9 * i`: position xyz, tangent xyz, up xyz of
 * its heartline point.
 */
#ifndef COASTER_API_H
#define COASTER_API_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Snapshot indices (see the layout above).
enum {
    COASTER_SNAP_T = 0,
    COASTER_SNAP_S = 1,
    COASTER_SNAP_V = 2,
    COASTER_SNAP_A = 3,
    COASTER_SNAP_LAP = 4,
    COASTER_SNAP_G_VERTICAL = 5,
    COASTER_SNAP_G_LATERAL = 6,
    COASTER_SNAP_G_LONGITUDINAL = 7,
    COASTER_SNAP_ACTIVE_ZONE_MASK = 8,
    COASTER_SNAP_AT_REST_IN_STATION = 9,
    COASTER_SNAP_DISPATCHED = 10,
    COASTER_SNAP_CAR_COUNT = 11,
    COASTER_SNAP_RIDE_COMPLETE = 12,
    COASTER_SNAP_HEADER = 13,   /* index of car 0's position x */
    COASTER_SNAP_CAR_STRIDE = 9 /* doubles per car */
};

/// Parse a baked track (`.trk`) and reset to the station start. Returns 0 on success; nonzero
/// means failure, with the reason in `coaster_last_error()` and any previous ride kept.
int coaster_load(const uint8_t *trk, size_t len);
/// Message of the most recent failure ("" if none yet). Never NULL.
const char *coaster_last_error(void);
/// Put the train back at the station start, undispatched, with t = 0.
void coaster_reset(void);
/// Release the train. Returns 1 if dispatched; 0 (ignored) unless the train is at rest in the
/// station, not yet dispatched since the last reset, and the ride is not complete.
int coaster_dispatch(void);
/// Advance @p n >= 0 fixed physics steps (n <= 0 does nothing). Returns 0 on success; nonzero
/// means failure (a step failed and stopped the run, or no ride is loaded), with the reason in
/// `coaster_last_error()`. The call blocks for the whole of @p n (about 3 ms per 1000 steps
/// natively), so callers must cap it (the web loop runs at most 250 per frame).
int coaster_step(int n);
/// Refresh and return the snapshot buffer, or NULL before a successful load.
const double *coaster_snapshot(void);
/// Number of doubles in the snapshot, or 0 before a successful load.
int coaster_snapshot_len(void);
/// Number of track samples.
int coaster_track_sample_count(void);
/// Track samples, stride 10: s, Hx, Hy, Hz, Tx, Ty, Tz, Ux, Uy, Uz (T = unit tangent).
const double *coaster_track_samples(void);
/// Number of force zones.
int coaster_zone_count(void);
/// Zones, stride 3: kind (1 TireDrive, 2 Chain, 3 Brake, 4 Station), s_begin, s_end.
const double *coaster_zones(void);
/// Track length (m), or 0 before a successful load.
double coaster_track_length(void);
/// Rider heartline height above the rail plane (m).
double coaster_heartline_height(void);

#ifdef __cplusplus
}
#endif

#endif
