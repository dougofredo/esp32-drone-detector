#include "drone_tracker.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

void drone_tracker_init(drone_tracker_t *tracker)
{
    if (!tracker) {
        return;
    }
    memset(tracker, 0, sizeof(*tracker));
}

void drone_tracker_clear(drone_tracker_t *tracker)
{
    if (!tracker) {
        return;
    }
    memset(tracker->entries, 0, sizeof(tracker->entries));
}

static drone_entry_t *find_or_alloc_entry(drone_tracker_t *tracker,
                                          const drone_parsed_frame_t *frame,
                                          uint64_t now_ms)
{
    /* 1. Exact MAC + source match (primary key) */
    for (size_t i = 0; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
        drone_entry_t *e = &tracker->entries[i];
        if (e->in_use && e->source == frame->source && memcmp(e->mac, frame->mac, 6) == 0) {
            return e;
        }
    }

    /* 2. Upgrade match: same MAC transitioning from dji_wifi -> wifi_rid */
    if (frame->source == DRONE_SRC_WIFI_RID) {
        for (size_t i = 0; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
            drone_entry_t *e = &tracker->entries[i];
            if (e->in_use && e->source == DRONE_SRC_DJI_WIFI &&
                memcmp(e->mac, frame->mac, 6) == 0) {
                e->source = DRONE_SRC_WIFI_RID;
                return e;
            }
        }
    }

    /* 3. Allocate a free slot */
    for (size_t i = 0; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
        if (!tracker->entries[i].in_use) {
            drone_entry_t *e = &tracker->entries[i];
            memset(e, 0, sizeof(*e));
            e->in_use        = true;
            e->source        = frame->source;
            memcpy(e->mac, frame->mac, 6);
            e->rssi          = frame->rssi;
            e->max_rssi      = frame->rssi;
            e->first_seen_ms = now_ms;
            e->last_seen_ms  = now_ms;
            return e;
        }
    }

    /* 4. Table full — evict least-recently-seen entry */
    size_t oldest_idx = 0;
    uint64_t oldest_ts = tracker->entries[0].last_seen_ms;
    for (size_t i = 1; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
        if (tracker->entries[i].last_seen_ms < oldest_ts) {
            oldest_ts = tracker->entries[i].last_seen_ms;
            oldest_idx = i;
        }
    }
    drone_entry_t *e = &tracker->entries[oldest_idx];
    memset(e, 0, sizeof(*e));
    e->in_use        = true;
    e->source        = frame->source;
    memcpy(e->mac, frame->mac, 6);
    e->rssi          = frame->rssi;
    e->max_rssi      = frame->rssi;
    e->first_seen_ms = now_ms;
    e->last_seen_ms  = now_ms;
    return e;
}

const drone_entry_t *drone_tracker_update(drone_tracker_t *tracker,
                                          const drone_parsed_frame_t *frame,
                                          uint64_t now_ms)
{
    if (!tracker || !frame || frame->source == DRONE_SRC_UNKNOWN) {
        return NULL;
    }

    tracker->total_frames_ingested++;
    drone_entry_t *e = find_or_alloc_entry(tracker, frame, now_ms);

    e->rssi         = frame->rssi;
    if (frame->rssi > e->max_rssi || e->packet_count == 0) {
        e->max_rssi = frame->rssi;
    }
    if (frame->channel != 0) {
        e->channel = frame->channel;
    }
    e->last_seen_ms = now_ms;
    e->packet_count++;

    if (frame->valid_fields & DRONE_FIELD_DRONE_ID) {
        /* Prefer real serial/ODID over fallback SSID if already populated */
        bool current_is_ssid = (e->valid_fields & DRONE_FIELD_SSID) &&
                               (strcmp(e->drone_id, e->ssid) == 0);
        bool incoming_is_ssid = (frame->valid_fields & DRONE_FIELD_SSID) &&
                                (strcmp(frame->drone_id, frame->ssid) == 0);
        if (!(e->valid_fields & DRONE_FIELD_DRONE_ID) || current_is_ssid || !incoming_is_ssid) {
            strncpy(e->drone_id, frame->drone_id, sizeof(e->drone_id) - 1);
            e->drone_id[sizeof(e->drone_id) - 1] = '\0';
            e->id_type = frame->id_type;
            e->ua_type = frame->ua_type;
            e->valid_fields |= DRONE_FIELD_DRONE_ID;
        }
    }

    if (frame->valid_fields & DRONE_FIELD_OPERATOR_ID) {
        strncpy(e->operator_id, frame->operator_id, sizeof(e->operator_id) - 1);
        e->operator_id[sizeof(e->operator_id) - 1] = '\0';
        e->valid_fields |= DRONE_FIELD_OPERATOR_ID;
    }

    if (frame->valid_fields & DRONE_FIELD_SELF_ID) {
        strncpy(e->self_id, frame->self_id, sizeof(e->self_id) - 1);
        e->self_id[sizeof(e->self_id) - 1] = '\0';
        e->valid_fields |= DRONE_FIELD_SELF_ID;
    }

    if (frame->valid_fields & DRONE_FIELD_SSID) {
        strncpy(e->ssid, frame->ssid, sizeof(e->ssid) - 1);
        e->ssid[sizeof(e->ssid) - 1] = '\0';
        e->valid_fields |= DRONE_FIELD_SSID;
    }

    if (frame->valid_fields & DRONE_FIELD_LOCATION) {
        e->lat = frame->lat;
        e->lon = frame->lon;
        e->status = frame->status;
        e->heading_deg = frame->heading_deg;
        e->valid_fields |= DRONE_FIELD_LOCATION;
    }

    if (frame->valid_fields & DRONE_FIELD_ALTITUDE) {
        e->alt_m = frame->alt_m;
        e->valid_fields |= DRONE_FIELD_ALTITUDE;
    }

    if (frame->valid_fields & DRONE_FIELD_SPEED) {
        e->speed_mps = frame->speed_mps;
        e->vspeed_mps = frame->vspeed_mps;
        e->valid_fields |= DRONE_FIELD_SPEED;
    }

    if (frame->valid_fields & DRONE_FIELD_PILOT_LOC) {
        e->pilot_lat = frame->pilot_lat;
        e->pilot_lon = frame->pilot_lon;
        e->valid_fields |= DRONE_FIELD_PILOT_LOC;
    }

    return e;
}

size_t drone_tracker_prune(drone_tracker_t *tracker,
                           uint64_t now_ms,
                           uint64_t expire_ms)
{
    if (!tracker) {
        return 0;
    }
    size_t pruned = 0;
    for (size_t i = 0; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
        drone_entry_t *e = &tracker->entries[i];
        if (e->in_use && now_ms >= e->last_seen_ms &&
            (now_ms - e->last_seen_ms) > expire_ms) {
            e->in_use = false;
            pruned++;
        }
    }
    return pruned;
}

size_t drone_tracker_active_stats(const drone_tracker_t *tracker,
                                  uint64_t now_ms,
                                  uint64_t window_ms,
                                  int8_t *strongest_rssi_out)
{
    if (!tracker) {
        return 0;
    }
    size_t active = 0;
    int8_t best_rssi = -127;

    for (size_t i = 0; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
        const drone_entry_t *e = &tracker->entries[i];
        if (!e->in_use) {
            continue;
        }
        if (now_ms >= e->last_seen_ms && (now_ms - e->last_seen_ms) <= window_ms) {
            if (active == 0 || e->rssi > best_rssi) {
                best_rssi = e->rssi;
            }
            active++;
        }
    }

    if (strongest_rssi_out && active > 0) {
        *strongest_rssi_out = best_rssi;
    }
    return active;
}

/* Write a JSON-escaped quoted string (or null if empty/absent) */
static int append_json_str(char *buf, size_t buf_len, size_t *pos, const char *s, bool present)
{
    if (!present || !s || s[0] == '\0') {
        int n = snprintf(buf + *pos, buf_len - *pos, "null");
        if (n < 0 || (size_t)n >= buf_len - *pos) {
            return -1;
        }
        *pos += (size_t)n;
        return 0;
    }

    if (*pos + 2 >= buf_len) {
        return -1;
    }
    buf[(*pos)++] = '"';
    for (const char *p = s; *p != '\0'; ++p) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') {
            if (*pos + 3 >= buf_len) {
                return -1;
            }
            buf[(*pos)++] = '\\';
            buf[(*pos)++] = (char)c;
        } else if (c >= 0x20 && c <= 0x7E) {
            if (*pos + 2 >= buf_len) {
                return -1;
            }
            buf[(*pos)++] = (char)c;
        }
    }
    buf[(*pos)++] = '"';
    buf[*pos] = '\0';
    return 0;
}

static int append_fmt(char *buf, size_t buf_len, size_t *pos, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf + *pos, buf_len - *pos, fmt, args);
    va_end(args);
    if (n < 0 || (size_t)n >= buf_len - *pos) {
        return -1;
    }
    *pos += (size_t)n;
    return 0;
}

int drone_entry_to_ndjson(const drone_entry_t *entry,
                          uint64_t timestamp_ms,
                          char *buf,
                          size_t buf_len)
{
    if (!entry || !buf || buf_len < 64) {
        return -1;
    }

    char mac_str[18];
    drone_format_mac(entry->mac, mac_str, sizeof(mac_str));

    size_t pos = 0;
    if (append_fmt(buf, buf_len, &pos,
                   "{\"timestamp_ms\":%" PRIu64
                   ",\"source\":\"%s\""
                   ",\"mac\":\"%s\""
                   ",\"rssi\":%d"
                   ",\"channel\":%u"
                   ",\"drone_id\":",
                   timestamp_ms,
                   drone_source_to_str(entry->source),
                   mac_str,
                   (int)entry->rssi,
                   (unsigned)entry->channel) < 0) {
        return -1;
    }

    if (append_json_str(buf, buf_len, &pos, entry->drone_id,
                        (entry->valid_fields & DRONE_FIELD_DRONE_ID) != 0) < 0) {
        return -1;
    }

    if (append_fmt(buf, buf_len, &pos, ",\"operator_id\":") < 0) {
        return -1;
    }
    if (append_json_str(buf, buf_len, &pos, entry->operator_id,
                        (entry->valid_fields & DRONE_FIELD_OPERATOR_ID) != 0) < 0) {
        return -1;
    }

    if (entry->valid_fields & DRONE_FIELD_LOCATION) {
        if (append_fmt(buf, buf_len, &pos, ",\"lat\":%.7f,\"lon\":%.7f",
                       entry->lat, entry->lon) < 0) {
            return -1;
        }
    } else {
        if (append_fmt(buf, buf_len, &pos, ",\"lat\":null,\"lon\":null") < 0) {
            return -1;
        }
    }

    if (entry->valid_fields & DRONE_FIELD_ALTITUDE) {
        if (append_fmt(buf, buf_len, &pos, ",\"alt_m\":%.1f", (double)entry->alt_m) < 0) {
            return -1;
        }
    } else {
        if (append_fmt(buf, buf_len, &pos, ",\"alt_m\":null") < 0) {
            return -1;
        }
    }

    if (entry->valid_fields & DRONE_FIELD_SPEED) {
        if (append_fmt(buf, buf_len, &pos, ",\"speed_mps\":%.2f", (double)entry->speed_mps) < 0) {
            return -1;
        }
    } else {
        if (append_fmt(buf, buf_len, &pos, ",\"speed_mps\":null") < 0) {
            return -1;
        }
    }

    if (entry->valid_fields & DRONE_FIELD_PILOT_LOC) {
        if (append_fmt(buf, buf_len, &pos, ",\"pilot_lat\":%.7f,\"pilot_lon\":%.7f",
                       entry->pilot_lat, entry->pilot_lon) < 0) {
            return -1;
        }
    } else {
        if (append_fmt(buf, buf_len, &pos, ",\"pilot_lat\":null,\"pilot_lon\":null") < 0) {
            return -1;
        }
    }

    if (entry->valid_fields & DRONE_FIELD_SSID) {
        if (append_fmt(buf, buf_len, &pos, ",\"ssid\":") < 0) {
            return -1;
        }
        if (append_json_str(buf, buf_len, &pos, entry->ssid, true) < 0) {
            return -1;
        }
    }

    if (append_fmt(buf, buf_len, &pos, "}") < 0) {
        return -1;
    }

    return (int)pos;
}

int drone_tracker_format_table(const drone_tracker_t *tracker,
                               uint64_t now_ms,
                               char *buf,
                               size_t buf_len)
{
    if (!tracker || !buf || buf_len < 128) {
        return -1;
    }

    size_t pos = 0;
    size_t count = 0;

    if (append_fmt(buf, buf_len, &pos,
                   "\r\n%-8s %-17s %4s %3s %-20s %-11s %-11s %6s %5s %4s\r\n"
                   "-------- ----------------- ---- --- -------------------- ----------- ----------- ------ ----- ----\r\n",
                   "SOURCE", "MAC", "RSSI", "CH", "DRONE_ID", "LAT", "LON", "ALT_M", "SPD", "AGE") < 0) {
        return (int)pos;
    }

    for (size_t i = 0; i < DRONE_TRACKER_MAX_ENTRIES; ++i) {
        const drone_entry_t *e = &tracker->entries[i];
        if (!e->in_use) {
            continue;
        }
        count++;

        char mac_str[18];
        drone_format_mac(e->mac, mac_str, sizeof(mac_str));

        const char *id_str = (e->valid_fields & DRONE_FIELD_DRONE_ID) ? e->drone_id : "-";
        char lat_str[16], lon_str[16], alt_str[12], spd_str[12];

        if (e->valid_fields & DRONE_FIELD_LOCATION) {
            snprintf(lat_str, sizeof(lat_str), "%10.6f", e->lat);
            snprintf(lon_str, sizeof(lon_str), "%10.6f", e->lon);
        } else {
            snprintf(lat_str, sizeof(lat_str), "%11s", "-");
            snprintf(lon_str, sizeof(lon_str), "%11s", "-");
        }

        if (e->valid_fields & DRONE_FIELD_ALTITUDE) {
            snprintf(alt_str, sizeof(alt_str), "%6.1f", (double)e->alt_m);
        } else {
            snprintf(alt_str, sizeof(alt_str), "%6s", "-");
        }

        if (e->valid_fields & DRONE_FIELD_SPEED) {
            snprintf(spd_str, sizeof(spd_str), "%5.1f", (double)e->speed_mps);
        } else {
            snprintf(spd_str, sizeof(spd_str), "%5s", "-");
        }

        uint32_t age_s = (now_ms >= e->last_seen_ms) ? (uint32_t)((now_ms - e->last_seen_ms) / 1000U) : 0U;

        if (append_fmt(buf, buf_len, &pos,
                       "%-8s %-17s %4d %3u %-20.20s %-11s %-11s %s %s %3us\r\n",
                       drone_source_to_str(e->source),
                       mac_str,
                       (int)e->rssi,
                       (unsigned)e->channel,
                       id_str,
                       lat_str,
                       lon_str,
                       alt_str,
                       spd_str,
                       age_s) < 0) {
            break;
        }
    }

    if (count == 0) {
        append_fmt(buf, buf_len, &pos, "(no drones currently tracked)\r\n");
    }

    return (int)pos;
}
