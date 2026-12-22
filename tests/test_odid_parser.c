#include "drone_tracker.h"
#include "odid_parser.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define EXPECT_TRUE(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: expected true: %s\n", __FILE__, __LINE__, #cond); \
        g_failures++; \
    } \
} while (0)

#define EXPECT_FALSE(cond) EXPECT_TRUE(!(cond))

#define EXPECT_EQ_INT(a, b) do { \
    long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { \
        fprintf(stderr, "FAIL %s:%d: %s (%lld) != %s (%lld)\n", \
                __FILE__, __LINE__, #a, _a, #b, _b); \
        g_failures++; \
    } \
} while (0)

#define EXPECT_STR_EQ(a, b) do { \
    if (strcmp((a), (b)) != 0) { \
        fprintf(stderr, "FAIL %s:%d: \"%s\" != \"%s\"\n", __FILE__, __LINE__, (a), (b)); \
        g_failures++; \
    } \
} while (0)

#define EXPECT_NEAR(a, b, eps) do { \
    double _da = (double)(a), _db = (double)(b); \
    if (fabs(_da - _db) > (eps)) { \
        fprintf(stderr, "FAIL %s:%d: %.7f != %.7f (eps=%.7f)\n", \
                __FILE__, __LINE__, _da, _db, (double)(eps)); \
        g_failures++; \
    } \
} while (0)

/* ---------- Helpers to synthesize realistic frames ---------- */

static void write_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void write_i16_le(uint8_t *p, int16_t v)
{
    write_u16_le(p, (uint16_t)v);
}

static void write_i32_le(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFF);
    p[1] = (uint8_t)((u >> 8) & 0xFF);
    p[2] = (uint8_t)((u >> 16) & 0xFF);
    p[3] = (uint8_t)((u >> 24) & 0xFF);
}

static void build_odid_basic_id(uint8_t msg[25], uint8_t id_type, uint8_t ua_type, const char *id)
{
    memset(msg, 0, 25);
    msg[0] = (uint8_t)((ODID_MSG_BASIC_ID << 4) | 0x02);
    msg[1] = (uint8_t)((id_type << 4) | (ua_type & 0x0F));
    size_t n = strlen(id);
    if (n > 20) n = 20;
    memcpy(msg + 2, id, n);
}

static void build_odid_location(uint8_t msg[25],
                                double lat, double lon,
                                float alt_geo_m, float speed_mps,
                                float heading_deg, float vspeed_mps)
{
    memset(msg, 0, 25);
    msg[0] = (uint8_t)((ODID_MSG_LOCATION << 4) | 0x02);
    uint8_t ew = (heading_deg >= 180.0f) ? 1 : 0;
    uint8_t dir = (uint8_t)(ew ? (heading_deg - 180.0f) : heading_deg);
    msg[1] = (uint8_t)((2 << 4) | (ew << 1)); /* Airborne, speed mult 0 (0.25 m/s) */
    msg[2] = dir;
    msg[3] = (uint8_t)(speed_mps / 0.25f + 0.5f);
    msg[4] = (uint8_t)(int8_t)(vspeed_mps / 0.5f);
    write_i32_le(msg + 5, (int32_t)llround(lat * 1e7));
    write_i32_le(msg + 9, (int32_t)llround(lon * 1e7));
    write_u16_le(msg + 13, 0); /* pressure alt invalid -> should pick geodetic */
    write_u16_le(msg + 15, (uint16_t)llround((alt_geo_m + 1000.0f) * 2.0f));
    write_u16_le(msg + 17, (uint16_t)llround((30.0f + 1000.0f) * 2.0f));
}

static void build_odid_system(uint8_t msg[25], double pilot_lat, double pilot_lon)
{
    memset(msg, 0, 25);
    msg[0] = (uint8_t)((ODID_MSG_SYSTEM << 4) | 0x02);
    msg[1] = 0x05; /* EU classification + Live GNSS operator location */
    write_i32_le(msg + 2, (int32_t)llround(pilot_lat * 1e7));
    write_i32_le(msg + 6, (int32_t)llround(pilot_lon * 1e7));
}

static void build_odid_operator_id(uint8_t msg[25], const char *op_id)
{
    memset(msg, 0, 25);
    msg[0] = (uint8_t)((ODID_MSG_OPERATOR_ID << 4) | 0x02);
    msg[1] = 0x00;
    size_t n = strlen(op_id);
    if (n > 20) n = 20;
    memcpy(msg + 2, op_id, n);
}

static size_t build_80211_beacon_hdr(uint8_t *buf, const uint8_t sa[6])
{
    memset(buf, 0, 36);
    buf[0] = 0x80; /* Type 0 (Mgmt), Subtype 8 (Beacon) */
    buf[1] = 0x00;
    memset(buf + 4, 0xFF, 6); /* DA = broadcast */
    memcpy(buf + 10, sa, 6);  /* SA */
    memcpy(buf + 16, sa, 6);  /* BSSID */
    return 36;
}

/* ---------- Test cases ---------- */

static void test_wifi_beacon_odid_message_pack(void)
{
    uint8_t frame[256];
    const uint8_t mac[6] = {0x60, 0x60, 0x1F, 0x11, 0x22, 0x33};
    size_t pos = build_80211_beacon_hdr(frame, mac);

    /* SSID IE: "RID-TEST" */
    const char *ssid = "RID-TEST";
    frame[pos++] = 0x00;
    frame[pos++] = (uint8_t)strlen(ssid);
    memcpy(frame + pos, ssid, strlen(ssid));
    pos += strlen(ssid);

    /* DS Parameter Set IE: Channel 6 */
    frame[pos++] = 0x03;
    frame[pos++] = 0x01;
    frame[pos++] = 6;

    /* Vendor IE: ODID Message Pack with 4 messages (3 + 100 = 103 bytes payload) */
    uint8_t pack[3 + 4 * 25];
    pack[0] = (uint8_t)((ODID_MSG_MESSAGE_PACK << 4) | 0x02);
    pack[1] = 25;
    pack[2] = 4;
    build_odid_basic_id(pack + 3, 1, 2, "1581F5FJD23010000123");
    build_odid_location(pack + 3 + 25, 51.5073510, -0.1277580, 45.5f, 12.5f, 270.0f, 1.5f);
    build_odid_system(pack + 3 + 50, 51.5070000, -0.1280000);
    build_odid_operator_id(pack + 3 + 75, "GBR-OP-1234567890");

    frame[pos++] = 0xDD;
    frame[pos++] = (uint8_t)(5 + sizeof(pack));
    frame[pos++] = 0xFA;
    frame[pos++] = 0x0B;
    frame[pos++] = 0xBC;
    frame[pos++] = 0x0D;
    frame[pos++] = 0x42; /* msg counter */
    memcpy(frame + pos, pack, sizeof(pack));
    pos += sizeof(pack);

    drone_parsed_frame_t out;
    EXPECT_TRUE(odid_parse_wifi_frame(frame, pos, -54, 6, &out));
    EXPECT_EQ_INT(out.source, DRONE_SRC_WIFI_RID);
    EXPECT_EQ_INT(out.rssi, -54);
    EXPECT_EQ_INT(out.channel, 6);
    EXPECT_TRUE(out.is_dji_oui);
    EXPECT_STR_EQ(out.drone_id, "1581F5FJD23010000123");
    EXPECT_STR_EQ(out.operator_id, "GBR-OP-1234567890");
    EXPECT_NEAR(out.lat, 51.5073510, 1e-6);
    EXPECT_NEAR(out.lon, -0.1277580, 1e-6);
    EXPECT_NEAR(out.alt_m, 45.5, 0.1);
    EXPECT_NEAR(out.speed_mps, 12.5, 0.05);
    EXPECT_NEAR(out.heading_deg, 270.0, 0.5);
    EXPECT_NEAR(out.pilot_lat, 51.5070000, 1e-6);
    EXPECT_NEAR(out.pilot_lon, -0.1280000, 1e-6);
}

static void test_wifi_nan_action_odid(void)
{
    uint8_t frame[256];
    memset(frame, 0, sizeof(frame));
    const uint8_t mac[6] = {0xAA, 0xBB, 0xCC, 0x10, 0x20, 0x30};

    /* 802.11 Action frame header (type 0, subtype 0x0D -> 0xD0) */
    frame[0] = 0xD0;
    /* NAN cluster multicast DA 51:6F:9A:01:00:00 */
    const uint8_t nan_da[6] = {0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00};
    memcpy(frame + 4, nan_da, 6);
    memcpy(frame + 10, mac, 6);
    memcpy(frame + 16, nan_da, 6);

    size_t pos = 24;
    frame[pos++] = 0x04; /* Public Action */
    frame[pos++] = 0x09; /* Vendor Specific */
    frame[pos++] = 0x50; /* WFA OUI */
    frame[pos++] = 0x6F;
    frame[pos++] = 0x9A;
    frame[pos++] = 0x13; /* NAN SDF */

    /* Build Service Descriptor Attribute (0x03) with a 2-byte matching filter + Service Info */
    uint8_t pack[3 + 2 * 25];
    pack[0] = (uint8_t)((ODID_MSG_MESSAGE_PACK << 4) | 0x02);
    pack[1] = 25;
    pack[2] = 2;
    build_odid_basic_id(pack + 3, 2, 2, "UK-CAA-DRONE-99");
    build_odid_location(pack + 3 + 25, 53.4807590, -2.2426310, 120.0f, 8.25f, 90.0f, -0.5f);

    uint8_t sda_body[128];
    size_t sp = 0;
    const uint8_t odid_hash[6] = {0x88, 0x69, 0x19, 0x9D, 0x92, 0x09};
    memcpy(sda_body + sp, odid_hash, 6); sp += 6;
    sda_body[sp++] = 0x01; /* Instance ID */
    sda_body[sp++] = 0x00; /* Requestor Instance ID */
    sda_body[sp++] = (uint8_t)((1U << 2) | (1U << 4)); /* Publish + Matching Filter + Service Info */
    sda_body[sp++] = 2;    /* Matching filter length */
    sda_body[sp++] = 0xAA;
    sda_body[sp++] = 0xBB;
    sda_body[sp++] = (uint8_t)(1 + sizeof(pack)); /* Service Info len */
    sda_body[sp++] = 0x07; /* Message counter */
    memcpy(sda_body + sp, pack, sizeof(pack));
    sp += sizeof(pack);

    frame[pos++] = 0x03; /* SDA Attr ID */
    write_u16_le(frame + pos, (uint16_t)sp);
    pos += 2;
    memcpy(frame + pos, sda_body, sp);
    pos += sp;

    drone_parsed_frame_t out;
    EXPECT_TRUE(odid_parse_wifi_frame(frame, pos, -67, 6, &out));
    EXPECT_EQ_INT(out.source, DRONE_SRC_WIFI_RID);
    EXPECT_STR_EQ(out.drone_id, "UK-CAA-DRONE-99");
    EXPECT_NEAR(out.lat, 53.4807590, 1e-6);
    EXPECT_NEAR(out.lon, -2.2426310, 1e-6);
    EXPECT_NEAR(out.alt_m, 120.0, 0.1);
    EXPECT_NEAR(out.speed_mps, 8.25, 0.05);
}

static void test_ble_odid_multi_packet_merge(void)
{
    const uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02};
    uint8_t adv[31];
    drone_parsed_frame_t f;
    drone_tracker_t tracker;
    drone_tracker_init(&tracker);

    /* Helper header for BLE legacy ODID AD structure: len=30 (1+2+1+1+25), type=0x16 */
    adv[0] = 30;
    adv[1] = 0x16;
    adv[2] = 0xFA;
    adv[3] = 0xFF;
    adv[4] = 0x0D;

    /* Packet 1: Basic ID */
    adv[5] = 0x01;
    build_odid_basic_id(adv + 6, 1, 2, "1581F7FLIP0000001");
    EXPECT_TRUE(odid_parse_ble_adv(adv, 31, mac, -48, 37, &f));
    EXPECT_EQ_INT(f.source, DRONE_SRC_BLE_RID);
    const drone_entry_t *e = drone_tracker_update(&tracker, &f, 1000);
    EXPECT_TRUE(e != NULL);

    /* Packet 2: Location */
    adv[5] = 0x02;
    build_odid_location(adv + 6, 51.4545130, -2.5879100, 18.0f, 3.5f, 45.0f, 0.0f);
    EXPECT_TRUE(odid_parse_ble_adv(adv, 31, mac, -46, 38, &f));
    e = drone_tracker_update(&tracker, &f, 1200);
    EXPECT_TRUE(e != NULL);

    /* Packet 3: System (Pilot location) */
    adv[5] = 0x03;
    build_odid_system(adv + 6, 51.4540000, -2.5875000);
    EXPECT_TRUE(odid_parse_ble_adv(adv, 31, mac, -45, 39, &f));
    e = drone_tracker_update(&tracker, &f, 1400);

    /* Packet 4: Operator ID */
    adv[5] = 0x04;
    build_odid_operator_id(adv + 6, "GBR-OP-FLIPTEST");
    EXPECT_TRUE(odid_parse_ble_adv(adv, 31, mac, -44, 37, &f));
    e = drone_tracker_update(&tracker, &f, 1600);

    /* Merged entry must have all fields */
    EXPECT_EQ_INT(e->packet_count, 4);
    EXPECT_STR_EQ(e->drone_id, "1581F7FLIP0000001");
    EXPECT_STR_EQ(e->operator_id, "GBR-OP-FLIPTEST");
    EXPECT_NEAR(e->lat, 51.4545130, 1e-6);
    EXPECT_NEAR(e->lon, -2.5879100, 1e-6);
    EXPECT_NEAR(e->alt_m, 18.0, 0.1);
    EXPECT_NEAR(e->speed_mps, 3.5, 0.05);
    EXPECT_NEAR(e->pilot_lat, 51.4540000, 1e-6);
    EXPECT_NEAR(e->pilot_lon, -2.5875000, 1e-6);

    /* Validate NDJSON serialization */
    char json[512];
    int n = drone_entry_to_ndjson(e, 1600, json, sizeof(json));
    EXPECT_TRUE(n > 0);
    EXPECT_TRUE(strstr(json, "\"timestamp_ms\":1600") != NULL);
    EXPECT_TRUE(strstr(json, "\"source\":\"ble_rid\"") != NULL);
    EXPECT_TRUE(strstr(json, "\"mac\":\"DE:AD:BE:EF:01:02\"") != NULL);
    EXPECT_TRUE(strstr(json, "\"drone_id\":\"1581F7FLIP0000001\"") != NULL);
    EXPECT_TRUE(strstr(json, "\"operator_id\":\"GBR-OP-FLIPTEST\"") != NULL);
    EXPECT_TRUE(strstr(json, "\"alt_m\":18.0") != NULL);
    EXPECT_TRUE(strstr(json, "\"speed_mps\":3.50") != NULL);
    printf("SAMPLE_NDJSON: %s\n", json);
}

static void test_dji_enhanced_wifi_droneid_ie(void)
{
    uint8_t frame[256];
    const uint8_t mac[6] = {0x48, 0x1C, 0xB9, 0xAA, 0xBB, 0xCC}; /* DJI 2022 OUI */
    size_t pos = build_80211_beacon_hdr(frame, mac);

    /* SSID IE */
    const char *ssid = "MAVIC-AIR-1234";
    frame[pos++] = 0x00;
    frame[pos++] = (uint8_t)strlen(ssid);
    memcpy(frame + pos, ssid, strlen(ssid));
    pos += strlen(ssid);

    /* DJI Vendor IE (OUI 26:37:12, subcmd 0x10) */
    uint8_t dji_ie[3 + 4 + 57];
    memset(dji_ie, 0, sizeof(dji_ie));
    dji_ie[0] = 0x26;
    dji_ie[1] = 0x37;
    dji_ie[2] = 0x12;
    dji_ie[3] = 0x58;
    dji_ie[4] = 0x62;
    dji_ie[5] = 0x13;
    dji_ie[6] = 0x10; /* Flight Telemetry subcommand */

    uint8_t *rec = dji_ie + 7;
    rec[0] = 2; /* version 2 */
    write_u16_le(rec + 1, 100);
    write_u16_le(rec + 3, 0x0001);
    memcpy(rec + 5, "1581F45TB2201ABC", 16);

    const double scale = 174532.92519943295;
    write_i32_le(rec + 21, (int32_t)llround(-0.1419 * scale)); /* lon */
    write_i32_le(rec + 25, (int32_t)llround(51.5014 * scale)); /* lat */
    write_i16_le(rec + 29, 62);   /* altitude m */
    write_i16_le(rec + 31, 40);   /* height m */
    write_i16_le(rec + 33, 300);  /* v_north = 3.00 m/s */
    write_i16_le(rec + 35, 400);  /* v_east  = 4.00 m/s -> total 5.00 m/s */
    write_i16_le(rec + 37, 50);   /* v_up    = 0.50 m/s */
    write_i32_le(rec + 45, (int32_t)llround(-0.1425 * scale)); /* home lon */
    write_i32_le(rec + 49, (int32_t)llround(51.5010 * scale)); /* home lat */

    frame[pos++] = 0xDD;
    frame[pos++] = (uint8_t)sizeof(dji_ie);
    memcpy(frame + pos, dji_ie, sizeof(dji_ie));
    pos += sizeof(dji_ie);

    drone_parsed_frame_t out;
    EXPECT_TRUE(odid_parse_wifi_frame(frame, pos, -41, 11, &out));
    EXPECT_EQ_INT(out.source, DRONE_SRC_DJI_WIFI);
    EXPECT_TRUE(out.is_dji_ie);
    EXPECT_TRUE(out.is_dji_oui);
    EXPECT_STR_EQ(out.drone_id, "1581F45TB2201ABC");
    EXPECT_NEAR(out.lat, 51.5014, 1e-4);
    EXPECT_NEAR(out.lon, -0.1419, 1e-4);
    EXPECT_NEAR(out.alt_m, 62.0, 0.5);
    EXPECT_NEAR(out.speed_mps, 5.0, 0.05);
    EXPECT_NEAR(out.pilot_lat, 51.5010, 1e-4);
    EXPECT_NEAR(out.pilot_lon, -0.1425, 1e-4);
}

static void test_dji_flip_wifi_direct_oui_and_ssid(void)
{
    uint8_t frame[128];
    /* 2025 DJI OUI 04:A8:5A + DJI Flip Wi-Fi Direct SSID */
    const uint8_t flip_mac[6] = {0x04, 0xA8, 0x5A, 0x12, 0x34, 0x56};
    size_t pos = build_80211_beacon_hdr(frame, flip_mac);

    const char *ssid = "DJI-Flip-8A2C";
    frame[pos++] = 0x00;
    frame[pos++] = (uint8_t)strlen(ssid);
    memcpy(frame + pos, ssid, strlen(ssid));
    pos += strlen(ssid);

    drone_parsed_frame_t out;
    EXPECT_TRUE(odid_parse_wifi_frame(frame, pos, -35, 6, &out));
    EXPECT_EQ_INT(out.source, DRONE_SRC_DJI_WIFI);
    EXPECT_TRUE(out.is_dji_oui);
    EXPECT_TRUE(out.is_dji_ssid);
    EXPECT_STR_EQ(out.drone_id, "DJI-Flip-8A2C");
    EXPECT_STR_EQ(out.ssid, "DJI-Flip-8A2C");

    /* Also test randomized MAC with DJI SSID prefix only */
    const uint8_t rand_mac[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
    pos = build_80211_beacon_hdr(frame, rand_mac);
    const char *ssid2 = "FLIP-99AA";
    frame[pos++] = 0x00;
    frame[pos++] = (uint8_t)strlen(ssid2);
    memcpy(frame + pos, ssid2, strlen(ssid2));
    pos += strlen(ssid2);

    EXPECT_TRUE(odid_parse_wifi_frame(frame, pos, -42, 1, &out));
    EXPECT_EQ_INT(out.source, DRONE_SRC_DJI_WIFI);
    EXPECT_FALSE(out.is_dji_oui);
    EXPECT_TRUE(out.is_dji_ssid);
    EXPECT_STR_EQ(out.drone_id, "FLIP-99AA");
}

static void test_negative_and_malformed_frames(void)
{
    uint8_t frame[128];
    const uint8_t router_mac[6] = {0xAC, 0x84, 0xC6, 0x01, 0x02, 0x03};
    size_t pos = build_80211_beacon_hdr(frame, router_mac);
    const char *ssid = "BTHub6-HomeWiFi";
    frame[pos++] = 0x00;
    frame[pos++] = (uint8_t)strlen(ssid);
    memcpy(frame + pos, ssid, strlen(ssid));
    pos += strlen(ssid);

    drone_parsed_frame_t out;
    EXPECT_FALSE(odid_parse_wifi_frame(frame, pos, -60, 1, &out));

    /* Truncated Wi-Fi frame */
    EXPECT_FALSE(odid_parse_wifi_frame(frame, 10, -60, 1, &out));
    EXPECT_FALSE(odid_parse_wifi_frame(NULL, 100, -60, 1, &out));

    /* Non-ODID BLE advertisement (e.g. Apple/Tile service UUID 0xFEED) */
    const uint8_t non_odid_ble[] = {
        0x02, 0x01, 0x06,
        0x07, 0x16, 0xED, 0xFE, 0x01, 0x02, 0x03, 0x04
    };
    EXPECT_FALSE(odid_parse_ble_adv(non_odid_ble, sizeof(non_odid_ble), router_mac, -70, 37, &out));

    /* Malformed ODID message pack with bogus single_size */
    uint8_t bad_pack[30];
    memset(bad_pack, 0, sizeof(bad_pack));
    bad_pack[0] = 0xF2;
    bad_pack[1] = 10; /* invalid single size (must be 25) */
    bad_pack[2] = 1;
    EXPECT_FALSE(odid_parse_payload(bad_pack, sizeof(bad_pack), &out));
}

static void test_tracker_active_stats_prune_and_table(void)
{
    drone_tracker_t tracker;
    drone_tracker_init(&tracker);

    drone_parsed_frame_t f1;
    memset(&f1, 0, sizeof(f1));
    f1.source = DRONE_SRC_DJI_WIFI;
    f1.mac[0] = 0x04; f1.mac[1] = 0xA8; f1.mac[2] = 0x5A;
    f1.rssi = -52;
    f1.channel = 6;
    strcpy(f1.drone_id, "DJI-Flip-Test");
    f1.valid_fields = DRONE_FIELD_DRONE_ID;

    drone_parsed_frame_t f2 = f1;
    f2.source = DRONE_SRC_WIFI_RID;
    f2.mac[5] = 0x99;
    f2.rssi = -38;
    strcpy(f2.drone_id, "1581F_STRONG");
    f2.lat = 51.5; f2.lon = -0.1; f2.alt_m = 25.0f; f2.speed_mps = 4.2f;
    f2.valid_fields = DRONE_FIELD_DRONE_ID | DRONE_FIELD_LOCATION | DRONE_FIELD_ALTITUDE | DRONE_FIELD_SPEED;

    drone_tracker_update(&tracker, &f1, 10000);
    drone_tracker_update(&tracker, &f2, 15000);

    int8_t strongest = -127;
    size_t active = drone_tracker_active_stats(&tracker, 18000, DRONE_ACTIVE_WINDOW_MS, &strongest);
    EXPECT_EQ_INT(active, 2);
    EXPECT_EQ_INT(strongest, -38);

    /* At t=22000ms, f1 (last seen 10000ms) is >10s old, only f2 is active */
    active = drone_tracker_active_stats(&tracker, 22000, DRONE_ACTIVE_WINDOW_MS, &strongest);
    EXPECT_EQ_INT(active, 1);
    EXPECT_EQ_INT(strongest, -38);

    /* Render summary table */
    char table[1024];
    int tlen = drone_tracker_format_table(&tracker, 22000, table, sizeof(table));
    EXPECT_TRUE(tlen > 0);
    EXPECT_TRUE(strstr(table, "DJI-Flip-Test") != NULL);
    EXPECT_TRUE(strstr(table, "1581F_STRONG") != NULL);

    /* Prune entries older than 60s at t=75000ms -> f1 pruned, f2 kept (age 60s) */
    size_t pruned = drone_tracker_prune(&tracker, 75000, DRONE_DEFAULT_EXPIRE_MS);
    EXPECT_EQ_INT(pruned, 1);
    /* At t=76000ms -> f2 pruned too */
    pruned = drone_tracker_prune(&tracker, 76000, DRONE_DEFAULT_EXPIRE_MS);
    EXPECT_EQ_INT(pruned, 1);
}

int main(void)
{
    test_wifi_beacon_odid_message_pack();
    test_wifi_nan_action_odid();
    test_ble_odid_multi_packet_merge();
    test_dji_enhanced_wifi_droneid_ie();
    test_dji_flip_wifi_direct_oui_and_ssid();
    test_negative_and_malformed_frames();
    test_tracker_active_stats_prune_and_table();

    if (g_failures == 0) {
        printf("ALL UNIT TESTS PASSED\n");
        return 0;
    }
    fprintf(stderr, "UNIT TESTS FAILED: %d failure(s)\n", g_failures);
    return 1;
}
