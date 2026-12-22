#include "odid_parser.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* IEEE-registered SZ DJI Technology Co., Ltd. MA-L OUIs */
static const uint8_t k_dji_ouis[][3] = {
    {0x04, 0xA8, 0x5A},
    {0x0C, 0x9A, 0xE6},
    {0x34, 0xD2, 0x62},
    {0x48, 0x1C, 0xB9},
    {0x4C, 0x43, 0xF6},
    {0x58, 0xB8, 0x58},
    {0x60, 0x60, 0x1F},
    {0x88, 0x29, 0x85},
    {0x8C, 0x58, 0x23},
    {0xE4, 0x7A, 0x2C},
};

/* Common DJI Wi-Fi Direct / SoftAP SSID prefixes (case-insensitive) */
static const char *const k_dji_ssid_prefixes[] = {
    "DJI-",
    "DJI_",
    "FLIP-",
    "FLIP_",
    "MINI-",
    "MINI_",
    "MINI3-",
    "MINI4-",
    "MAVIC-",
    "MAVIC_",
    "NEO-",
    "NEO_",
    "AVATA-",
    "AVATA_",
    "SPARK-",
    "TELLO-",
    "RMTT-",
    "PHANTOM",
    "INSPIRE",
    "MATRICE",
    "AIR-",
    "AIR2",
    "AIR3",
};

/* OpenDroneID Wi-Fi Beacon Vendor IE OUI + Type */
static const uint8_t k_odid_wifi_oui[3] = {0xFA, 0x0B, 0xBC};
static const uint8_t k_odid_app_code    = 0x0D;

/* Wi-Fi Alliance NAN OUI + SDF type + OpenDroneID Service ID hash */
static const uint8_t k_wfa_oui[3]             = {0x50, 0x6F, 0x9A};
static const uint8_t k_nan_sdf_type           = 0x13;
static const uint8_t k_odid_nan_service_id[6] = {0x88, 0x69, 0x19, 0x9D, 0x92, 0x09};

/* DJI Enhanced Wi-Fi DroneID Vendor IE OUI */
static const uint8_t k_dji_ie_oui[3] = {0x26, 0x37, 0x12};

/* Radian-to-degree scale factor used in DJI DroneID (pi/180 * 1e7) */
static const double k_dji_coord_scale = 174532.92519943295;

/* ---------- Portable little-endian readers ---------- */

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int16_t read_i16_le(const uint8_t *p)
{
    return (int16_t)read_u16_le(p);
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static int32_t read_i32_le(const uint8_t *p)
{
    return (int32_t)read_u32_le(p);
}

/* ---------- String helpers ---------- */

static void copy_clean_ascii(char *dst, size_t dst_size, const uint8_t *src, size_t src_len)
{
    if (dst_size == 0) {
        return;
    }
    size_t out_idx = 0;
    for (size_t i = 0; i < src_len && out_idx + 1 < dst_size; ++i) {
        uint8_t c = src[i];
        if (c == '\0') {
            break;
        }
        if (c >= 0x20 && c <= 0x7E) {
            dst[out_idx++] = (char)c;
        }
    }
    /* Trim trailing whitespace */
    while (out_idx > 0 && dst[out_idx - 1] == ' ') {
        --out_idx;
    }
    dst[out_idx] = '\0';
}

static void format_hex_id(char *dst, size_t dst_size, const uint8_t *src, size_t src_len)
{
    static const char hex[] = "0123456789ABCDEF";
    /* Find last non-zero byte so trailing zero-padding doesn't clutter output */
    size_t actual_len = src_len;
    while (actual_len > 0 && src[actual_len - 1] == 0) {
        --actual_len;
    }
    if (actual_len == 0) {
        if (dst_size > 0) {
            dst[0] = '\0';
        }
        return;
    }
    size_t pos = 0;
    for (size_t i = 0; i < actual_len && pos + 2 < dst_size; ++i) {
        dst[pos++] = hex[(src[i] >> 4) & 0x0F];
        dst[pos++] = hex[src[i] & 0x0F];
    }
    dst[pos] = '\0';
}

static bool ascii_starts_with_ci(const char *str, const char *prefix)
{
    while (*prefix != '\0') {
        if (*str == '\0') {
            return false;
        }
        if (toupper((unsigned char)*str) != toupper((unsigned char)*prefix)) {
            return false;
        }
        ++str;
        ++prefix;
    }
    return true;
}

/* ---------- Public helpers ---------- */

const char *drone_source_to_str(drone_source_t src)
{
    switch (src) {
    case DRONE_SRC_WIFI_RID: return "wifi_rid";
    case DRONE_SRC_BLE_RID:  return "ble_rid";
    case DRONE_SRC_DJI_WIFI: return "dji_wifi";
    default:                 return "unknown";
    }
}

void drone_format_mac(const uint8_t mac[6], char *buf, size_t buf_len)
{
    if (!buf || buf_len < 18) {
        if (buf && buf_len > 0) {
            buf[0] = '\0';
        }
        return;
    }
    snprintf(buf, buf_len, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool dji_is_known_oui(const uint8_t mac[6])
{
    if (!mac) {
        return false;
    }
    for (size_t i = 0; i < sizeof(k_dji_ouis) / sizeof(k_dji_ouis[0]); ++i) {
        if (mac[0] == k_dji_ouis[i][0] &&
            mac[1] == k_dji_ouis[i][1] &&
            mac[2] == k_dji_ouis[i][2]) {
            return true;
        }
    }
    return false;
}

bool dji_is_known_ssid(const char *ssid)
{
    if (!ssid || ssid[0] == '\0') {
        return false;
    }
    for (size_t i = 0; i < sizeof(k_dji_ssid_prefixes) / sizeof(k_dji_ssid_prefixes[0]); ++i) {
        if (ascii_starts_with_ci(ssid, k_dji_ssid_prefixes[i])) {
            return true;
        }
    }
    return false;
}

/* ---------- OpenDroneID 25-byte single message decoder ---------- */

static bool odid_parse_single_msg(const uint8_t msg[ODID_MESSAGE_SIZE],
                                  drone_parsed_frame_t *out)
{
    uint8_t msg_type  = (msg[0] >> 4) & 0x0F;
    uint8_t proto_ver = msg[0] & 0x0F;

    /* ASTM F3411 protocol versions are 0, 1, or 2 (allow up to 3 for forward compat) */
    if (proto_ver > 3) {
        return false;
    }

    switch (msg_type) {
    case ODID_MSG_BASIC_ID: {
        uint8_t id_type = (msg[1] >> 4) & 0x0F;
        uint8_t ua_type = msg[1] & 0x0F;
        if (id_type > 4) {
            return false;
        }
        out->id_type = id_type;
        out->ua_type = ua_type;
        if (id_type == 1 || id_type == 2) {
            copy_clean_ascii(out->drone_id, sizeof(out->drone_id), msg + 2, 20);
        } else if (id_type == 3 || id_type == 4) {
            format_hex_id(out->drone_id, sizeof(out->drone_id), msg + 2, 20);
        }
        if (out->drone_id[0] != '\0') {
            out->valid_fields |= DRONE_FIELD_DRONE_ID;
        }
        return true;
    }

    case ODID_MSG_LOCATION: {
        uint8_t status     = (msg[1] >> 4) & 0x0F;
        uint8_t ew_dir     = (msg[1] >> 1) & 0x01;
        uint8_t speed_mult = msg[1] & 0x01;

        out->status = status;

        /* Direction: 0..360 deg (361 = invalid) */
        uint16_t raw_dir = (uint16_t)msg[2] + (ew_dir ? 180U : 0U);
        if (raw_dir <= 360U) {
            out->heading_deg = (float)raw_dir;
        }

        /* Horizontal ground speed */
        uint8_t raw_hspeed = msg[3];
        if (speed_mult == 0) {
            if (raw_hspeed != 255U) {
                out->speed_mps = (float)raw_hspeed * 0.25f;
                out->valid_fields |= DRONE_FIELD_SPEED;
            }
        } else {
            if (raw_hspeed != 255U) {
                out->speed_mps = ((float)raw_hspeed * 0.75f) + (255.0f * 0.25f);
                out->valid_fields |= DRONE_FIELD_SPEED;
            }
        }

        /* Vertical speed (0.5 m/s units, 126 -> +63.0 m/s sentinel = invalid) */
        int8_t raw_vspeed = (int8_t)msg[4];
        if (raw_vspeed != 126) {
            out->vspeed_mps = (float)raw_vspeed * 0.5f;
        }

        /* Latitude / Longitude (1e-7 deg, 0/0 = invalid) */
        int32_t raw_lat = read_i32_le(msg + 5);
        int32_t raw_lon = read_i32_le(msg + 9);
        if ((raw_lat != 0 || raw_lon != 0) &&
            raw_lat >= -900000000 && raw_lat <= 900000000 &&
            raw_lon >= -1800000000 && raw_lon <= 1800000000) {
            out->lat = (double)raw_lat * 1e-7;
            out->lon = (double)raw_lon * 1e-7;
            out->valid_fields |= DRONE_FIELD_LOCATION;
        }

        /* Altitude: prefer Geodetic (15..16), else Pressure (13..14), else Height (17..18) */
        uint16_t alt_press  = read_u16_le(msg + 13);
        uint16_t alt_geo    = read_u16_le(msg + 15);
        uint16_t height_raw = read_u16_le(msg + 17);
        if (alt_geo != 0) {
            out->alt_m = ((float)alt_geo * 0.5f) - 1000.0f;
            out->valid_fields |= DRONE_FIELD_ALTITUDE;
        } else if (alt_press != 0) {
            out->alt_m = ((float)alt_press * 0.5f) - 1000.0f;
            out->valid_fields |= DRONE_FIELD_ALTITUDE;
        } else if (height_raw != 0) {
            out->alt_m = ((float)height_raw * 0.5f) - 1000.0f;
            out->valid_fields |= DRONE_FIELD_ALTITUDE;
        }
        return true;
    }

    case ODID_MSG_AUTH:
        /* Valid ODID frame type; authentication payload not surfaced in summary */
        return true;

    case ODID_MSG_SELF_ID: {
        copy_clean_ascii(out->self_id, sizeof(out->self_id), msg + 2, 23);
        if (out->self_id[0] != '\0') {
            out->valid_fields |= DRONE_FIELD_SELF_ID;
        }
        return true;
    }

    case ODID_MSG_SYSTEM: {
        int32_t op_lat = read_i32_le(msg + 2);
        int32_t op_lon = read_i32_le(msg + 6);
        if ((op_lat != 0 || op_lon != 0) &&
            op_lat >= -900000000 && op_lat <= 900000000 &&
            op_lon >= -1800000000 && op_lon <= 1800000000) {
            out->pilot_lat = (double)op_lat * 1e-7;
            out->pilot_lon = (double)op_lon * 1e-7;
            out->valid_fields |= DRONE_FIELD_PILOT_LOC;
        }
        return true;
    }

    case ODID_MSG_OPERATOR_ID: {
        copy_clean_ascii(out->operator_id, sizeof(out->operator_id), msg + 2, 20);
        if (out->operator_id[0] != '\0') {
            out->valid_fields |= DRONE_FIELD_OPERATOR_ID;
        }
        return true;
    }

    default:
        return false;
    }
}

bool odid_parse_payload(const uint8_t *data, size_t len, drone_parsed_frame_t *out)
{
    if (!data || !out || len < ODID_MESSAGE_SIZE) {
        return false;
    }

    uint8_t msg_type  = (data[0] >> 4) & 0x0F;
    uint8_t proto_ver = data[0] & 0x0F;
    if (proto_ver > 3) {
        return false;
    }

    if (msg_type == ODID_MSG_MESSAGE_PACK) {
        if (len < 3 + ODID_MESSAGE_SIZE) {
            return false;
        }
        uint8_t single_size = data[1];
        uint8_t pack_count  = data[2];
        if (single_size != ODID_MESSAGE_SIZE || pack_count == 0 || pack_count > 10) {
            return false;
        }
        size_t required = 3U + ((size_t)pack_count * ODID_MESSAGE_SIZE);
        if (len < required) {
            /* Decode as many complete messages as fit if frame was slightly truncated */
            pack_count = (uint8_t)((len - 3U) / ODID_MESSAGE_SIZE);
            if (pack_count == 0) {
                return false;
            }
        }
        bool any_ok = false;
        for (uint8_t i = 0; i < pack_count; ++i) {
            const uint8_t *sub = data + 3U + ((size_t)i * ODID_MESSAGE_SIZE);
            /* Disallow recursive message packs */
            if (((sub[0] >> 4) & 0x0F) == ODID_MSG_MESSAGE_PACK) {
                continue;
            }
            if (odid_parse_single_msg(sub, out)) {
                any_ok = true;
            }
        }
        return any_ok;
    }

    return odid_parse_single_msg(data, out);
}

/* ---------- DJI Enhanced Wi-Fi DroneID Vendor IE decoder ---------- */

/**
 * Decode DJI Vendor IE body starting immediately after the 3-byte OUI (26:37:12).
 * Standard layout (Kismet dot11_ie_221_dji_droneid):
 *   [0] vendor_type (typically 0x58)
 *   [1] unk1        (typically 0x62)
 *   [2] unk2        (typically 0x13)
 *   [3] subcommand  (0x10 = Flight Telemetry, 0x11 = Flight Purpose)
 *   [4..] record
 */
static void parse_dji_vendor_ie(const uint8_t *payload, size_t payload_len,
                                drone_parsed_frame_t *out)
{
    out->is_dji_ie = true;
    if (payload_len < 4) {
        return;
    }

    uint8_t subcmd = payload[3];
    const uint8_t *rec = payload + 4;
    size_t rec_len = payload_len - 4;

    if (subcmd == 0x10 && rec_len >= 53) {
        /*
         * Flight Telemetry Record (version 1 / 2):
         *   rec[0]      : version (u8)
         *   rec[1..2]   : seq (u16le)
         *   rec[3..4]   : state_info (u16le)
         *   rec[5..20]  : serial number (16 bytes ASCII)
         *   rec[21..24] : raw_lon (i32le, rad * 1e7)
         *   rec[25..28] : raw_lat (i32le, rad * 1e7)
         *   rec[29..30] : altitude (i16le, m)
         *   rec[31..32] : height (i16le, m)
         *   rec[33..34] : v_north (i16le, cm/s)
         *   rec[35..36] : v_east  (i16le, cm/s)
         *   rec[37..38] : v_up    (i16le, cm/s)
         *   rec[39..40] : pitch   (i16le)
         *   rec[41..42] : roll    (i16le)
         *   rec[43..44] : yaw     (i16le)
         *   rec[45..48] : home_lon (i32le, rad * 1e7)
         *   rec[49..52] : home_lat (i32le, rad * 1e7)
         */
        if (!(out->valid_fields & DRONE_FIELD_DRONE_ID)) {
            copy_clean_ascii(out->drone_id, sizeof(out->drone_id), rec + 5, 16);
            if (out->drone_id[0] != '\0') {
                out->valid_fields |= DRONE_FIELD_DRONE_ID;
            }
        }

        int32_t raw_lon = read_i32_le(rec + 21);
        int32_t raw_lat = read_i32_le(rec + 25);
        double lon = (double)raw_lon / k_dji_coord_scale;
        double lat = (double)raw_lat / k_dji_coord_scale;
        if ((raw_lat != 0 || raw_lon != 0) &&
            lat >= -90.0 && lat <= 90.0 &&
            lon >= -180.0 && lon <= 180.0) {
            out->lat = lat;
            out->lon = lon;
            out->valid_fields |= DRONE_FIELD_LOCATION;
        }

        int16_t alt    = read_i16_le(rec + 29);
        int16_t height = read_i16_le(rec + 31);
        out->alt_m = (alt != 0) ? (float)alt : (float)height;
        out->valid_fields |= DRONE_FIELD_ALTITUDE;

        float vn = (float)read_i16_le(rec + 33) * 0.01f;
        float ve = (float)read_i16_le(rec + 35) * 0.01f;
        float vu = (float)read_i16_le(rec + 37) * 0.01f;
        out->speed_mps  = sqrtf(vn * vn + ve * ve);
        out->vspeed_mps = vu;
        out->valid_fields |= DRONE_FIELD_SPEED;

        int32_t raw_home_lon = read_i32_le(rec + 45);
        int32_t raw_home_lat = read_i32_le(rec + 49);
        double home_lon = (double)raw_home_lon / k_dji_coord_scale;
        double home_lat = (double)raw_home_lat / k_dji_coord_scale;
        if ((raw_home_lat != 0 || raw_home_lon != 0) &&
            home_lat >= -90.0 && home_lat <= 90.0 &&
            home_lon >= -180.0 && home_lon <= 180.0) {
            out->pilot_lat = home_lat;
            out->pilot_lon = home_lon;
            out->valid_fields |= DRONE_FIELD_PILOT_LOC;
        }
    } else if (subcmd == 0x11 && rec_len >= 17) {
        /* Flight Purpose record: 16B serial, 1B id_len, id, 1B purpose_len, purpose */
        if (!(out->valid_fields & DRONE_FIELD_DRONE_ID)) {
            copy_clean_ascii(out->drone_id, sizeof(out->drone_id), rec, 16);
            if (out->drone_id[0] != '\0') {
                out->valid_fields |= DRONE_FIELD_DRONE_ID;
            }
        }
        size_t pos = 16;
        uint8_t id_len = rec[pos++];
        if (pos + id_len <= rec_len) {
            if (id_len > 0 && !(out->valid_fields & DRONE_FIELD_OPERATOR_ID)) {
                copy_clean_ascii(out->operator_id, sizeof(out->operator_id), rec + pos, id_len);
                if (out->operator_id[0] != '\0') {
                    out->valid_fields |= DRONE_FIELD_OPERATOR_ID;
                }
            }
            pos += id_len;
            if (pos < rec_len) {
                uint8_t purpose_len = rec[pos++];
                if (purpose_len > 0 && pos + purpose_len <= rec_len) {
                    copy_clean_ascii(out->self_id, sizeof(out->self_id), rec + pos, purpose_len);
                    if (out->self_id[0] != '\0') {
                        out->valid_fields |= DRONE_FIELD_SELF_ID;
                    }
                }
            }
        }
    }
}

/* ---------- Wi-Fi NAN Action Frame decoder ---------- */

static bool parse_wifi_nan_action(const uint8_t *body, size_t body_len,
                                  drone_parsed_frame_t *out)
{
    /* Public Action (0x04), Vendor Specific (0x09), WFA OUI (50:6F:9A), NAN SDF (0x13) */
    if (body_len < 6) {
        return false;
    }
    if (body[0] != 0x04 || body[1] != 0x09) {
        return false;
    }
    if (memcmp(body + 2, k_wfa_oui, 3) != 0 || body[5] != k_nan_sdf_type) {
        return false;
    }

    size_t pos = 6;
    bool decoded = false;

    while (pos + 3 <= body_len) {
        uint8_t attr_id   = body[pos];
        uint16_t attr_len = read_u16_le(body + pos + 1);
        pos += 3;
        if (pos + attr_len > body_len) {
            break;
        }

        if (attr_id == 0x03 && attr_len >= 9) {
            /* Service Descriptor Attribute (SDA) */
            const uint8_t *sda = body + pos;
            if (memcmp(sda, k_odid_nan_service_id, 6) == 0) {
                uint8_t svc_ctrl = sda[8];
                size_t sp = 9;

                /* Bit 2: Matching Filter Present */
                if (svc_ctrl & (1U << 2)) {
                    if (sp >= attr_len) {
                        pos += attr_len;
                        continue;
                    }
                    uint8_t mf_len = sda[sp++];
                    if (sp + mf_len > attr_len) {
                        pos += attr_len;
                        continue;
                    }
                    sp += mf_len;
                }

                /* Bit 3: Service Response Filter Present */
                if (svc_ctrl & (1U << 3)) {
                    if (sp >= attr_len) {
                        pos += attr_len;
                        continue;
                    }
                    uint8_t srf_len = sda[sp++];
                    if (sp + srf_len > attr_len) {
                        pos += attr_len;
                        continue;
                    }
                    sp += srf_len;
                }

                /* Bit 4: Service Info Present */
                if ((svc_ctrl & (1U << 4)) && sp < attr_len) {
                    uint8_t si_len = sda[sp++];
                    if (sp + si_len <= attr_len && si_len >= 1 + ODID_MESSAGE_SIZE) {
                        const uint8_t *si = sda + sp;
                        /*
                         * ASTM F3411-22a NAN Service Info: [msg_counter (1B), odid_payload...]
                         * Some transmitters prepend app code 0x0D before msg_counter.
                         */
                        if (odid_parse_payload(si + 1, (size_t)si_len - 1U, out)) {
                            decoded = true;
                        } else if (si[0] == k_odid_app_code && si_len >= 2 + ODID_MESSAGE_SIZE &&
                                   odid_parse_payload(si + 2, (size_t)si_len - 2U, out)) {
                            decoded = true;
                        }
                    }
                }
            }
        }
        pos += attr_len;
    }

    return decoded;
}

/* ---------- Public Wi-Fi frame entry point ---------- */

bool odid_parse_wifi_frame(const uint8_t *frame,
                           size_t len,
                           int8_t rssi,
                           uint8_t channel,
                           drone_parsed_frame_t *out)
{
    if (!frame || !out || len < 24) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->rssi    = rssi;
    out->channel = channel;

    uint8_t fc0     = frame[0];
    uint8_t type    = (fc0 >> 2) & 0x03;
    uint8_t subtype = (fc0 >> 4) & 0x0F;

    /* Only IEEE 802.11 Management frames (type == 0) */
    if (type != 0) {
        return false;
    }

    /* Address 2 = Transmitter / Source MAC */
    memcpy(out->mac, frame + 10, 6);
    out->is_dji_oui = dji_is_known_oui(out->mac);

    /* Case 1: Action frame (subtype 0x0D) — check Wi-Fi NAN OpenDroneID */
    if (subtype == 0x0D) {
        if (parse_wifi_nan_action(frame + 24, len - 24, out)) {
            out->source = DRONE_SRC_WIFI_RID;
            return true;
        }
        return false;
    }

    /* Case 2: Beacon (0x08) or Probe Response (0x05) */
    if (subtype != 0x08 && subtype != 0x05) {
        return false;
    }

    /* 24-byte MAC header + 12-byte fixed fields = 36 bytes before IEs */
    if (len < 36) {
        return false;
    }

    bool has_odid = false;
    size_t pos = 36;

    while (pos + 2 <= len) {
        uint8_t ie_id  = frame[pos];
        uint8_t ie_len = frame[pos + 1];
        pos += 2;

        if (pos + ie_len > len) {
            break;
        }

        const uint8_t *ie_data = frame + pos;

        if (ie_id == 0x00 && ie_len > 0 && ie_len <= 32) {
            /* SSID */
            copy_clean_ascii(out->ssid, sizeof(out->ssid), ie_data, ie_len);
            if (out->ssid[0] != '\0') {
                out->valid_fields |= DRONE_FIELD_SSID;
                out->is_dji_ssid = dji_is_known_ssid(out->ssid);
            }
        } else if (ie_id == 0x03 && ie_len == 1) {
            /* DS Parameter Set (current channel) — use if caller did not specify */
            if (out->channel == 0 && ie_data[0] >= 1 && ie_data[0] <= 14) {
                out->channel = ie_data[0];
            }
        } else if (ie_id == 0xDD && ie_len >= 4) {
            /* Vendor-Specific Information Element */
            if (memcmp(ie_data, k_odid_wifi_oui, 3) == 0 && ie_data[3] == k_odid_app_code) {
                /* OpenDroneID Wi-Fi Beacon IE: OUI(3) + 0x0D(1) + counter(1) + payload */
                if (ie_len >= 5 + ODID_MESSAGE_SIZE) {
                    if (odid_parse_payload(ie_data + 5, (size_t)ie_len - 5U, out)) {
                        has_odid = true;
                    }
                }
            } else if (memcmp(ie_data, k_dji_ie_oui, 3) == 0) {
                /* DJI Enhanced Wi-Fi DroneID / Vendor IE */
                parse_dji_vendor_ie(ie_data + 3, (size_t)ie_len - 3U, out);
            }
        }

        pos += ie_len;
    }

    if (has_odid) {
        out->source = DRONE_SRC_WIFI_RID;
        return true;
    }

    if (out->is_dji_ie || out->is_dji_oui || out->is_dji_ssid) {
        out->source = DRONE_SRC_DJI_WIFI;
        /* If no serial decoded from IE, use SSID as human-friendly identifier */
        if (!(out->valid_fields & DRONE_FIELD_DRONE_ID) &&
            (out->valid_fields & DRONE_FIELD_SSID)) {
            strncpy(out->drone_id, out->ssid, sizeof(out->drone_id) - 1);
            out->drone_id[sizeof(out->drone_id) - 1] = '\0';
            out->valid_fields |= DRONE_FIELD_DRONE_ID;
        }
        return true;
    }

    return false;
}

/* ---------- Public BLE advertisement entry point ---------- */

bool odid_parse_ble_adv(const uint8_t *adv_data,
                        size_t len,
                        const uint8_t mac[6],
                        int8_t rssi,
                        uint8_t channel,
                        drone_parsed_frame_t *out)
{
    if (!adv_data || !mac || !out || len < 6) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    memcpy(out->mac, mac, 6);
    out->rssi    = rssi;
    out->channel = channel;

    size_t pos = 0;
    bool decoded = false;

    while (pos < len) {
        uint8_t ad_len = adv_data[pos++];
        if (ad_len == 0 || pos + ad_len > len) {
            break;
        }
        uint8_t ad_type = adv_data[pos];
        const uint8_t *ad_body = adv_data + pos + 1;
        size_t body_len = (size_t)ad_len - 1U;

        /*
         * AD Type 0x16: Service Data - 16-bit UUID
         * OpenDroneID layout:
         *   [0..1] UUID 0xFFFA little-endian (0xFA, 0xFF)
         *   [2]    App code 0x0D
         *   [3]    Message counter
         *   [4..]  25-byte ODID message (or message pack on BLE 5)
         */
        if (ad_type == 0x16 && body_len >= 4 + ODID_MESSAGE_SIZE) {
            if (ad_body[0] == 0xFA && ad_body[1] == 0xFF && ad_body[2] == k_odid_app_code) {
                if (odid_parse_payload(ad_body + 4, body_len - 4U, out)) {
                    decoded = true;
                }
            }
        }

        pos += ad_len;
    }

    if (decoded) {
        out->source = DRONE_SRC_BLE_RID;
        return true;
    }
    return false;
}
