/* test_component.c: runs component.c on the PC with a fake UART and a fake clock.
 *
 *   make test
 *
 * Every check feeds real MAVLink frames in and decodes what comes out, so it
 * tests the same bytes a flight controller would see.
 */
#include <stdio.h>
#include <string.h>

#include "common/mavlink.h"
#include "component.h"
#include "port.h"

/* ---------------------------------------------------------------- fake port */

static uint32_t now_ms;
static uint8_t rxq[4096];
static int rx_len, rx_pos;
static uint8_t txq[65536];
static int tx_len;
static int tx_room = 4096;

uint32_t port_millis(void) { return now_ms; }
int port_read(uint8_t *buf, int max)
{
    int n = rx_len - rx_pos < max ? rx_len - rx_pos : max;
    memcpy(buf, rxq + rx_pos, n);
    rx_pos += n;
    return n;
}
int port_tx_free(void) { return tx_room; }
int port_write(const uint8_t *buf, int len)
{
    memcpy(txq + tx_len, buf, len);
    tx_len += len;
    return len;
}
void port_log(const char *text) { printf("    [component %6u ms] %s\n", now_ms, text); }

/* ------------------------------------------------------------------ helpers */

static int failures;
#define CHECK(cond, ...) do { if (cond) { printf("  ok   "); } else { printf("  FAIL "); failures++; } \
                              printf(__VA_ARGS__); printf("\n"); } while (0)

static void feed(const mavlink_message_t *msg)
{
    rx_len += mavlink_msg_to_send_buffer(rxq + rx_len, msg);
}

static void feed_raw(const uint8_t *b, int n)
{
    memcpy(rxq + rx_len, b, n);
    rx_len += n;
}

static void run_ms(uint32_t ms)              /* call app_loop once per millisecond */
{
    for (uint32_t i = 0; i < ms; i++) {
        now_ms++;
        app_loop();
    }
}

/* Decode everything the component sent since the last call. */
static mavlink_message_t out[512];
static int out_n;
static void collect(void)
{
    static mavlink_status_t st;
    static mavlink_message_t m;
    out_n = 0;
    for (int i = 0; i < tx_len; i++) {
        mavlink_status_t s;
        if (mavlink_frame_char_buffer(&m, &st, txq[i], &out[out_n], &s) == MAVLINK_FRAMING_OK && out_n < 511)
            out_n++;
    }
    tx_len = 0;
}

static int count(uint32_t msgid)
{
    int c = 0;
    for (int i = 0; i < out_n; i++)
        c += out[i].msgid == msgid;
    return c;
}

static const mavlink_message_t *first(uint32_t msgid)
{
    for (int i = 0; i < out_n; i++)
        if (out[i].msgid == msgid)
            return &out[i];
    return NULL;
}

static void command(uint8_t target_sys, uint8_t target_comp, uint16_t cmd, float p1, float p2)
{
    mavlink_message_t m;
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_1, &m, target_sys, target_comp,
                                       cmd, 0, p1, p2, 0, 0, 0, 0, 0);
    feed(&m);
}

static int ack_result(uint16_t cmd)
{
    for (int i = 0; i < out_n; i++)
        if (out[i].msgid == MAVLINK_MSG_ID_COMMAND_ACK && mavlink_msg_command_ack_get_command(&out[i]) == cmd)
            return mavlink_msg_command_ack_get_result(&out[i]);
    return -1;
}

static void param_set(const char *name, float value)
{
    mavlink_message_t m;
    mavlink_msg_param_set_pack_chan(255, 190, MAVLINK_COMM_1, &m, 7, 25, name, value, MAV_PARAM_TYPE_REAL32);
    feed(&m);
}

static float param_value_of(const char *name, int *found)
{
    *found = 0;
    float v = 0;
    for (int i = 0; i < out_n; i++)
        if (out[i].msgid == MAVLINK_MSG_ID_PARAM_VALUE) {
            mavlink_param_value_t pv;
            mavlink_msg_param_value_decode(&out[i], &pv);
            if (strncmp(pv.param_id, name, 16) == 0) {
                *found = 1;
                v = pv.param_value;
            }
        }
    return v;
}

static void autopilot_heartbeat(uint8_t sysid, int v1)
{
    mavlink_message_t m;
    mavlink_status_t *st = mavlink_get_channel_status(MAVLINK_COMM_2);
    if (v1) st->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    else st->flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    mavlink_msg_heartbeat_pack_chan(sysid, 1, MAVLINK_COMM_2, &m, MAV_TYPE_QUADROTOR,
                                    MAV_AUTOPILOT_PX4, 0, 0, MAV_STATE_STANDBY);
    feed(&m);
}

/* -------------------------------------------------------------------- tests */

int main(void)
{
    int found;
    app_setup();

    printf("1. Before any autopilot: 1 Hz heartbeat, 10 Hz distance, system ID 1\n");
    run_ms(3000);
    collect();
    CHECK(count(MAVLINK_MSG_ID_HEARTBEAT) == 3, "HEARTBEAT x%d in 3 s", count(MAVLINK_MSG_ID_HEARTBEAT));
    CHECK(count(MAVLINK_MSG_ID_DISTANCE_SENSOR) == 30, "DISTANCE_SENSOR x%d in 3 s", count(MAVLINK_MSG_ID_DISTANCE_SENSOR));
    const mavlink_message_t *hb = first(MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(hb && hb->sysid == 1 && hb->compid == 25 && mavlink_msg_heartbeat_get_autopilot(hb) == MAV_AUTOPILOT_INVALID,
          "heartbeat from 1/25, autopilot field = MAV_AUTOPILOT_INVALID");
    CHECK(hb && hb->magic == MAVLINK_STX, "sent as MAVLink 2");

    printf("2. Autopilot with system ID 7 appears: the component adopts it\n");
    autopilot_heartbeat(7, 0);
    run_ms(1000);
    collect();
    hb = first(MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(hb && hb->sysid == 7, "heartbeat now from system %d", hb ? hb->sysid : -1);

    printf("3. Commands: only the ones addressed to 7/25 get an answer\n");
    command(7, 25, MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_HEARTBEAT, 0);
    run_ms(1);
    collect();
    CHECK(ack_result(MAV_CMD_REQUEST_MESSAGE) == MAV_RESULT_ACCEPTED && out[0].msgid == MAVLINK_MSG_ID_COMMAND_ACK
          && count(MAVLINK_MSG_ID_HEARTBEAT) == 1, "REQUEST_MESSAGE(HEARTBEAT): ACK ACCEPTED, then HEARTBEAT");
    const mavlink_message_t *ack = first(MAVLINK_MSG_ID_COMMAND_ACK);
    CHECK(ack && mavlink_msg_command_ack_get_target_system(ack) == 255 &&
          mavlink_msg_command_ack_get_target_component(ack) == 190, "ACK addressed back to the sender 255/190");
    command(7, 1, MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_HEARTBEAT, 0);
    command(7, 0, MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_HEARTBEAT, 0);
    command(1, 25, MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_HEARTBEAT, 0);
    run_ms(1);
    collect();
    CHECK(count(MAVLINK_MSG_ID_COMMAND_ACK) == 0, "commands for 7/1, 7/0 (broadcast) and 1/25: no ACK");
    command(7, 25, MAV_CMD_DO_SET_SERVO, 1, 1500);
    command(7, 25, MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 0);
    run_ms(1);
    collect();
    CHECK(ack_result(MAV_CMD_DO_SET_SERVO) == MAV_RESULT_UNSUPPORTED, "unknown command: UNSUPPORTED");
    CHECK(ack_result(MAV_CMD_REQUEST_MESSAGE) == MAV_RESULT_DENIED, "REQUEST_MESSAGE for a message we don't have: DENIED");
    {
        mavlink_message_t m;
        mavlink_msg_command_int_pack_chan(255, 190, MAVLINK_COMM_1, &m, 7, 25, 0, MAV_CMD_REQUEST_MESSAGE, 0, 0,
                                          MAVLINK_MSG_ID_DISTANCE_SENSOR, 0, 0, 0, 0, 0, 0);
        feed(&m);
        run_ms(1);
        collect();
        CHECK(ack_result(MAV_CMD_REQUEST_MESSAGE) == MAV_RESULT_ACCEPTED && count(MAVLINK_MSG_ID_DISTANCE_SENSOR) == 1,
              "same request as COMMAND_INT: ACCEPTED, then DISTANCE_SENSOR");
    }

    printf("4. SET_MESSAGE_INTERVAL changes the distance rate\n");
    command(7, 25, MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_DISTANCE_SENSOR, 500000);
    run_ms(1);
    collect();
    CHECK(ack_result(MAV_CMD_SET_MESSAGE_INTERVAL) == MAV_RESULT_ACCEPTED, "500000 us: ACCEPTED");
    run_ms(3000);
    collect();
    CHECK(count(MAVLINK_MSG_ID_DISTANCE_SENSOR) == 6, "DISTANCE_SENSOR x%d in 3 s (2 Hz)", count(MAVLINK_MSG_ID_DISTANCE_SENSOR));
    command(7, 25, MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_MESSAGE_INTERVAL, MAVLINK_MSG_ID_DISTANCE_SENSOR);
    run_ms(1);
    collect();
    const mavlink_message_t *mi = first(MAVLINK_MSG_ID_MESSAGE_INTERVAL);
    CHECK(mi && mavlink_msg_message_interval_get_interval_us(mi) == 500000, "MESSAGE_INTERVAL reports %d us",
          mi ? (int)mavlink_msg_message_interval_get_interval_us(mi) : -2);
    command(7, 25, MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_DISTANCE_SENSOR, -1);
    run_ms(2000);
    collect();
    CHECK(count(MAVLINK_MSG_ID_DISTANCE_SENSOR) == 0, "-1: DISTANCE_SENSOR stops");
    command(7, 25, MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_DISTANCE_SENSOR, 10000);
    command(7, 25, MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_HEARTBEAT, 100000);
    run_ms(1);
    collect();
    CHECK(count(MAVLINK_MSG_ID_COMMAND_ACK) == 2 && ack_result(MAV_CMD_SET_MESSAGE_INTERVAL) == MAV_RESULT_DENIED,
          "100 Hz distance and a faster heartbeat: DENIED");
    command(7, 25, MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_DISTANCE_SENSOR, 0);
    run_ms(2000);
    collect();
    CHECK(count(MAVLINK_MSG_ID_DISTANCE_SENSOR) == 20, "0: back to the default 10 Hz (x%d in 2 s)", count(MAVLINK_MSG_ID_DISTANCE_SENSOR));

    printf("5. Parameters\n");
    {
        mavlink_message_t m;
        mavlink_msg_param_request_list_pack_chan(255, 190, MAVLINK_COMM_1, &m, 7, 25);
        feed(&m);
        run_ms(5);
        collect();
        int n = 0, idx_ok = 1;
        for (int i = 0; i < out_n; i++)
            if (out[i].msgid == MAVLINK_MSG_ID_PARAM_VALUE) {
                idx_ok &= mavlink_msg_param_value_get_param_index(&out[i]) == n &&
                          mavlink_msg_param_value_get_param_count(&out[i]) == 3;
                n++;
            }
        CHECK(n == 3 && idx_ok, "PARAM_REQUEST_LIST: %d PARAM_VALUE, index 0..2 of count 3", n);
    }
    param_set("RNG_RATE_HZ", 5);
    run_ms(1);
    collect();
    float v = param_value_of("RNG_RATE_HZ", &found);
    CHECK(found && v == 5, "PARAM_SET RNG_RATE_HZ 5: echoed %.1f", v);
    run_ms(2000);
    collect();
    CHECK(count(MAVLINK_MSG_ID_DISTANCE_SENSOR) == 10, "rate follows: x%d in 2 s", count(MAVLINK_MSG_ID_DISTANCE_SENSOR));
    param_set("RNG_RATE_HZ", 500);
    run_ms(1);
    collect();
    v = param_value_of("RNG_RATE_HZ", &found);
    CHECK(found && v == 5, "PARAM_SET 500 (out of range): echoed the old value %.1f", v);
    {
        mavlink_message_t m;
        mavlink_msg_param_request_read_pack_chan(255, 190, MAVLINK_COMM_1, &m, 7, 25, "RNG_MAX_CM", -1);
        feed(&m);
        mavlink_msg_param_request_read_pack_chan(255, 190, MAVLINK_COMM_1, &m, 7, 25, "", 1);
        feed(&m);
        run_ms(1);
        collect();
        float a = param_value_of("RNG_MAX_CM", &found);
        int f2;
        float b = param_value_of("RNG_ORIENT", &f2);
        CHECK(found && a == 400 && f2 && b == 25, "PARAM_REQUEST_READ by name (RNG_MAX_CM %.0f) and by index 1 (RNG_ORIENT %.0f)", a, b);
    }
    param_set("RNG_RATE_HZ", 10);
    param_set("NO_SUCH_PARAM", 1);
    run_ms(1);
    collect();
    CHECK(count(MAVLINK_MSG_ID_PARAM_VALUE) == 1, "unknown name: no answer (only RNG_RATE_HZ came back)");

    printf("6. Receive statistics\n");
    comp_stats_t before = comp_stats;
    {
        mavlink_message_t m;
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        mavlink_msg_heartbeat_pack_chan(7, 1, MAVLINK_COMM_2, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4, 0, 0, 0);
        int n = mavlink_msg_to_send_buffer(buf, &m);
        buf[n - 1] ^= 0x55;                               /* corrupt the checksum */
        feed_raw(buf, n);
        static const uint8_t junk[] = {0x00, 0x13, 0x37, 0x42};       /* line noise between frames */
        feed_raw(junk, sizeof junk);
        /* a valid-looking MAVLink 2 frame of message 42000, which common.xml doesn't define */
        static const uint8_t unknown[] = {0xfd, 2, 0, 0, 9, 7, 1, 0x10, 0xa4, 0x00, 0xaa, 0xbb, 0x12, 0x34};
        feed_raw(unknown, sizeof unknown);
        run_ms(1);
    }
    CHECK(comp_stats.rx_bad_crc == before.rx_bad_crc + 1, "corrupted HEARTBEAT counted as bad CRC");
    CHECK(comp_stats.rx_unknown == before.rx_unknown + 1 && comp_stats.last_unknown_id == 42000,
          "message 42000 counted as unknown, not as noise");
    autopilot_heartbeat(7, 0);
    run_ms(1);
    CHECK(comp_stats.rx_ok > before.rx_ok, "parser recovers: the next good frame is accepted");

    printf("7. UART buffer full: whole messages are skipped, never half of one\n");
    collect();
    tx_room = 20;                                          /* less than one DISTANCE_SENSOR */
    uint32_t dropped = comp_stats.tx_dropped;
    run_ms(1000);
    collect();
    CHECK(tx_len == 0 && out_n == 0 && comp_stats.tx_dropped > dropped,
          "nothing written, %u messages counted as dropped", (unsigned)(comp_stats.tx_dropped - dropped));
    tx_room = 4096;

    printf("8. Autopilot speaks MAVLink 1: the component follows\n");
    autopilot_heartbeat(7, 1);
    run_ms(1000);
    collect();
    hb = first(MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(hb && hb->magic == MAVLINK_STX_MAVLINK1, "heartbeat now sent as MAVLink 1");
    autopilot_heartbeat(7, 0);
    run_ms(1000);
    collect();
    hb = first(MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(hb && hb->magic == MAVLINK_STX, "and back to MAVLink 2");

    printf("9. Autopilot goes quiet\n");
    run_ms(3500);
    collect();
    CHECK(count(MAVLINK_MSG_ID_HEARTBEAT) >= 3, "still sending heartbeats while the autopilot is away");

    printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
