/* Reference encoder for test_odid_encode.py: reads one MAVLink message per line
 * from stdin, runs opendroneid-core-c (libmav2odid + libopendroneid) and prints
 * the 25 encoded bytes as hex, or FAIL.
 *
 *   B id_type ua_type uas_id_hex
 *   L status direction speed_h speed_v lat lon alt_baro alt_geo height_ref height h_acc v_acc b_acc s_acc timestamp ts_acc
 *   S description_type description_hex
 *   Y loc_type class_type op_lat op_lon area_count area_radius ceiling floor cat_eu class_eu op_alt timestamp
 *   O operator_id_type operator_id_hex
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mav2odid.h"

static void hex2bytes(const char *hex, uint8_t *out, size_t n)
{
    memset(out, 0, n);
    for (size_t i = 0; i < n && hex[2 * i] && hex[2 * i + 1]; i++) {
        unsigned v;
        sscanf(hex + 2 * i, "%2x", &v);
        out[i] = (uint8_t)v;
    }
}

static void print_result(int rc, const void *enc)
{
    if (rc != ODID_SUCCESS) { puts("FAIL"); return; }
    const uint8_t *p = enc;
    for (int i = 0; i < ODID_MESSAGE_SIZE; i++) printf("%02x", p[i]);
    putchar('\n');
}

int main(void)
{
    char line[1024], hex[256];
    while (fgets(line, sizeof line, stdin)) {
        mav2odid_t m2o;
        memset(&m2o, 0, sizeof m2o);
        if (line[0] == 'B') {
            mavlink_open_drone_id_basic_id_t b = {0};
            unsigned it, ut;
            sscanf(line + 2, "%u %u %255s", &it, &ut, hex);
            b.id_type = it; b.ua_type = ut;
            hex2bytes(hex, b.uas_id, sizeof b.uas_id);
            print_result(m2o_basicId(&m2o, &b), &m2o.basicIdEnc[0]);
        } else if (line[0] == 'L') {
            mavlink_open_drone_id_location_t l = {0};
            unsigned st, dir, sh, hr, ha, va, ba, sa, ta; int sv;
            sscanf(line + 2, "%u %u %u %d %d %d %f %f %u %f %u %u %u %u %f %u",
                   &st, &dir, &sh, &sv, &l.latitude, &l.longitude, &l.altitude_barometric,
                   &l.altitude_geodetic, &hr, &l.height, &ha, &va, &ba, &sa, &l.timestamp, &ta);
            l.status = st; l.direction = dir; l.speed_horizontal = sh; l.speed_vertical = sv;
            l.height_reference = hr; l.horizontal_accuracy = ha; l.vertical_accuracy = va;
            l.barometer_accuracy = ba; l.speed_accuracy = sa; l.timestamp_accuracy = ta;
            print_result(m2o_location(&m2o, &l), &m2o.locationEnc);
        } else if (line[0] == 'S') {
            mavlink_open_drone_id_self_id_t s = {0};
            unsigned t;
            sscanf(line + 2, "%u %255s", &t, hex);
            s.description_type = t;
            hex2bytes(hex, (uint8_t *)s.description, sizeof s.description);
            print_result(m2o_selfId(&m2o, &s), &m2o.selfIdEnc);
        } else if (line[0] == 'Y') {
            mavlink_open_drone_id_system_t y = {0};
            unsigned lt, ct, cnt, rad, cat, cls;
            sscanf(line + 2, "%u %u %d %d %u %u %f %f %u %u %f %u",
                   &lt, &ct, &y.operator_latitude, &y.operator_longitude, &cnt, &rad,
                   &y.area_ceiling, &y.area_floor, &cat, &cls, &y.operator_altitude_geo, &y.timestamp);
            y.operator_location_type = lt; y.classification_type = ct; y.area_count = cnt;
            y.area_radius = rad; y.category_eu = cat; y.class_eu = cls;
            print_result(m2o_system(&m2o, &y), &m2o.systemEnc);
        } else if (line[0] == 'O') {
            mavlink_open_drone_id_operator_id_t o = {0};
            unsigned t;
            sscanf(line + 2, "%u %255s", &t, hex);
            o.operator_id_type = t;
            hex2bytes(hex, (uint8_t *)o.operator_id, sizeof o.operator_id);
            print_result(m2o_operatorId(&m2o, &o), &m2o.operatorIdEnc);
        }
        fflush(stdout);
    }
    return 0;
}
