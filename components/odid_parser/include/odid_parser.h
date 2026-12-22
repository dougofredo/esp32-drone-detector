#ifndef ODID_PARSER_H
#define ODID_PARSER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Detection source classification (matches NDJSON `source` field).
 */
typedef enum {
    DRONE_SRC_UNKNOWN = 0,
    DRONE_SRC_WIFI_RID,  /* OpenDroneID Wi-Fi Beacon (FA:0B:BC:0D) or NAN */
    DRONE_SRC_BLE_RID,   /* OpenDroneID BLE Service Data (UUID 0xFFFA) */
    DRONE_SRC_DJI_WIFI   /* DJI Enhanced Wi-Fi DroneID (26:37:12) or DJI OUI/SSID */
} drone_source_t;

/**
 * OpenDroneID message type nibbles (ASTM F3411 / ASD-STAN prEN 4709-002).
 */
typedef enum {
    ODID_MSG_BASIC_ID     = 0x0,
    ODID_MSG_LOCATION     = 0x1,
    ODID_MSG_AUTH         = 0x2,
    ODID_MSG_SELF_ID      = 0x3,
    ODID_MSG_SYSTEM       = 0x4,
    ODID_MSG_OPERATOR_ID  = 0x5,
    ODID_MSG_MESSAGE_PACK = 0xF
} odid_msg_type_t;

#define ODID_MESSAGE_SIZE       25
#define ODID_STR_MAX_LEN        48
#define ODID_SSID_MAX_LEN       33

/**
 * Field presence bitmask for a parsed drone frame update.
 */
#define DRONE_FIELD_DRONE_ID    (1U << 0)
#define DRONE_FIELD_OPERATOR_ID (1U << 1)
#define DRONE_FIELD_LOCATION    (1U << 2)
#define DRONE_FIELD_ALTITUDE    (1U << 3)
#define DRONE_FIELD_SPEED       (1U << 4)
#define DRONE_FIELD_PILOT_LOC   (1U << 5)
#define DRONE_FIELD_SELF_ID     (1U << 6)
#define DRONE_FIELD_SSID        (1U << 7)

/**
 * Decoded telemetry / identity update extracted from a single RX frame.
 * Check `valid_fields` bits before reading optional fields.
 */
typedef struct {
    drone_source_t source;
    uint8_t  mac[6];
    int8_t   rssi;
    uint8_t  channel;           /* 1-13 for Wi-Fi, 37/38/39 or 0 for BLE */

    uint32_t valid_fields;      /* Bitmask of DRONE_FIELD_* */

    uint8_t  id_type;           /* ODID Basic ID type (1=Serial, 2=CAA, 3=UUID, 4=Session) */
    uint8_t  ua_type;           /* ODID UA type (2=Helicopter/Multirotor, etc.) */
    char     drone_id[ODID_STR_MAX_LEN];
    char     operator_id[ODID_STR_MAX_LEN];
    char     self_id[ODID_STR_MAX_LEN];
    char     ssid[ODID_SSID_MAX_LEN];

    double   lat;               /* Degrees, WGS-84 */
    double   lon;               /* Degrees, WGS-84 */
    float    alt_m;             /* Meters (Geodetic preferred, else Pressure/Height) */
    float    speed_mps;         /* Horizontal ground speed in m/s */
    float    vspeed_mps;        /* Vertical speed in m/s */
    float    heading_deg;       /* Track direction in degrees [0, 360) */
    uint8_t  status;            /* ODID operational status (1=Ground, 2=Airborne, ...) */

    double   pilot_lat;         /* Operator / Home latitude (degrees) */
    double   pilot_lon;         /* Operator / Home longitude (degrees) */

    bool     is_dji_ie;         /* True if parsed from DJI 26:37:12 vendor IE */
    bool     is_dji_oui;        /* True if source MAC matches a known DJI OUI */
    bool     is_dji_ssid;       /* True if SSID matches a known DJI prefix */
} drone_parsed_frame_t;

/**
 * Return the NDJSON string name for a drone_source_t.
 */
const char *drone_source_to_str(drone_source_t src);

/**
 * Format a 6-byte MAC address as "AA:BB:CC:DD:EE:FF" (buf >= 18 bytes).
 */
void drone_format_mac(const uint8_t mac[6], char *buf, size_t buf_len);

/**
 * Check if a 6-byte MAC address belongs to SZ DJI Technology Co., Ltd.
 */
bool dji_is_known_oui(const uint8_t mac[6]);

/**
 * Check if an SSID matches a known DJI drone/controller Wi-Fi prefix.
 */
bool dji_is_known_ssid(const char *ssid);

/**
 * Parse a single 25-byte OpenDroneID message (Basic ID, Location, Self-ID,
 * System, Operator ID) or a Message Pack (type 0xF) into `out`.
 *
 * Returns true if at least one valid OpenDroneID message was decoded.
 */
bool odid_parse_payload(const uint8_t *data, size_t len, drone_parsed_frame_t *out);

/**
 * Parse a raw IEEE 802.11 management frame (Beacon, Probe Response, or NAN
 * Public Action frame) captured in Wi-Fi promiscuous mode.
 *
 * Extracts:
 *  - OpenDroneID Wi-Fi Beacon Vendor IE (OUI FA:0B:BC, type 0x0D)
 *  - OpenDroneID Wi-Fi NAN Service Discovery Frame (OUI 50:6F:9A, type 0x13)
 *  - DJI Enhanced Wi-Fi DroneID Vendor IE (OUI 26:37:12)
 *  - Known DJI MAC OUI and/or DJI SSID prefixes
 *
 * Returns true if the frame is identified as a drone / Remote ID / DJI frame.
 */
bool odid_parse_wifi_frame(const uint8_t *frame,
                           size_t len,
                           int8_t rssi,
                           uint8_t channel,
                           drone_parsed_frame_t *out);

/**
 * Parse raw BLE advertisement payload bytes (sequence of AD structures:
 * [length, type, data...]) looking for OpenDroneID Service Data
 * (AD Type 0x16, 16-bit Service UUID 0xFFFA, App Code 0x0D).
 *
 * Returns true if a valid OpenDroneID BLE payload was decoded.
 */
bool odid_parse_ble_adv(const uint8_t *adv_data,
                        size_t len,
                        const uint8_t mac[6],
                        int8_t rssi,
                        uint8_t channel,
                        drone_parsed_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ODID_PARSER_H */
