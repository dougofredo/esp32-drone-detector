#ifndef DRONE_TRACKER_H
#define DRONE_TRACKER_H

#include "odid_parser.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DRONE_TRACKER_MAX_ENTRIES   24
#define DRONE_ACTIVE_WINDOW_MS      10000U   /* 10s LED alert window */
#define DRONE_DEFAULT_EXPIRE_MS     60000U   /* 60s table eviction window */

/**
 * Merged state for one tracked drone (keyed by MAC address, or by drone_id
 * when MAC randomization occurs on the same source).
 */
typedef struct {
    bool           in_use;
    drone_source_t source;
    uint8_t        mac[6];
    int8_t         rssi;
    int8_t         max_rssi;
    uint8_t        channel;

    uint64_t       first_seen_ms;
    uint64_t       last_seen_ms;
    uint32_t       packet_count;

    uint32_t       valid_fields;
    uint8_t        id_type;
    uint8_t        ua_type;
    char           drone_id[ODID_STR_MAX_LEN];
    char           operator_id[ODID_STR_MAX_LEN];
    char           self_id[ODID_STR_MAX_LEN];
    char           ssid[ODID_SSID_MAX_LEN];

    double         lat;
    double         lon;
    float          alt_m;
    float          speed_mps;
    float          vspeed_mps;
    float          heading_deg;
    uint8_t        status;

    double         pilot_lat;
    double         pilot_lon;
} drone_entry_t;

typedef struct {
    drone_entry_t entries[DRONE_TRACKER_MAX_ENTRIES];
    uint32_t      total_frames_ingested;
} drone_tracker_t;

/**
 * Initialize or reset a tracker instance.
 */
void drone_tracker_init(drone_tracker_t *tracker);

/**
 * Clear all tracked entries.
 */
void drone_tracker_clear(drone_tracker_t *tracker);

/**
 * Merge a decoded frame into the tracker table.
 * Returns a pointer to the updated entry (or NULL on invalid arguments).
 */
const drone_entry_t *drone_tracker_update(drone_tracker_t *tracker,
                                          const drone_parsed_frame_t *frame,
                                          uint64_t now_ms);

/**
 * Evict entries that haven't been heard from in `expire_ms` milliseconds.
 * Returns the number of evicted entries.
 */
size_t drone_tracker_prune(drone_tracker_t *tracker,
                           uint64_t now_ms,
                           uint64_t expire_ms);

/**
 * Count entries heard within `window_ms` of `now_ms`.
 * If `strongest_rssi_out` is non-NULL and at least one drone is active,
 * writes the highest (closest to 0 dBm) RSSI among active drones.
 */
size_t drone_tracker_active_stats(const drone_tracker_t *tracker,
                                  uint64_t now_ms,
                                  uint64_t window_ms,
                                  int8_t *strongest_rssi_out);

/**
 * Format a single drone_entry_t as one NDJSON line (without trailing newline).
 * Output keys:
 *   timestamp_ms, source, mac, rssi, channel, drone_id, operator_id,
 *   lat, lon, alt_m, speed_mps, pilot_lat, pilot_lon (+ optional ssid)
 *
 * Returns number of characters written (excluding NUL), or negative on error.
 */
int drone_entry_to_ndjson(const drone_entry_t *entry,
                          uint64_t timestamp_ms,
                          char *buf,
                          size_t buf_len);

/**
 * Format a human-readable ASCII summary table of tracked drones into `buf`.
 * Returns number of characters written (excluding NUL).
 */
int drone_tracker_format_table(const drone_tracker_t *tracker,
                               uint64_t now_ms,
                               char *buf,
                               size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* DRONE_TRACKER_H */
