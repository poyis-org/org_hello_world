/* component.c: a complete MAVLink peripheral for a microcontroller.
 *
 * Same rangefinder as beginner/hello_component.c, plus what a component needs
 * to live on a real vehicle:
 *   - follows the autopilot: adopts its system ID and MAVLink version, notices when it goes away
 *   - parameter protocol: PARAM_REQUEST_LIST / PARAM_REQUEST_READ / PARAM_SET
 *   - command protocol over COMMAND_LONG and COMMAND_INT: REQUEST_MESSAGE, SET_MESSAGE_INTERVAL
 *   - message scheduling that never blocks and never sends half a frame
 *   - receive statistics that tell line noise from "message my headers don't know"
 *
 * Board-specific code lives behind port.h; nothing here touches hardware.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MAVLINK_COMM_NUM_BUFFERS 1  /* one UART, one parser state (~300 bytes of RAM) */
#include "common/mavlink.h"         /* c_library_v2 d1beb068 = the XML PX4 v1.17.0 is built from */
#include "component.h"
#include "port.h"

#define MY_COMPID            MAV_COMP_ID_USER1
#define CHAN                 MAVLINK_COMM_0
#define AUTOPILOT_TIMEOUT_MS 3000   /* three missed heartbeats */
#define STATS_PERIOD_MS      10000

comp_stats_t comp_stats;

/* ---------------------------------------------------------------- identity */

static uint8_t  my_sysid = 1;        /* until the autopilot tells us its own */
static int      autopilot_ok;
static uint32_t autopilot_seen_ms;

/* -------------------------------------------------------------- parameters */

typedef struct {
    char  name[17];                   /* 16 characters max on the wire, no terminator needed there */
    float value, min, max;
} param_t;

static param_t params[] = {
    {"RNG_RATE_HZ", 10, 0, 50},       /* DISTANCE_SENSOR rate after boot, 0 = off */
    {"RNG_ORIENT", 25, 0, 100},       /* MAV_SENSOR_ORIENTATION, 25 = facing down */
    {"RNG_MAX_CM", 400, 20, 4000},    /* reported max_distance */
};
#define PARAM_COUNT ((int)(sizeof params / sizeof params[0]))
enum { P_RATE, P_ORIENT, P_MAX };

static int param_list_next = -1;      /* >= 0 while answering PARAM_REQUEST_LIST */

/* -------------------------------------------------------------- scheduling */

static uint32_t distance_interval_ms; /* 0 = not sent */
static uint32_t last_heartbeat_ms, last_distance_ms, last_stats_ms;

static uint32_t default_distance_interval(void)
{
    float hz = params[P_RATE].value;
    return hz > 0 ? (uint32_t)(1000.0f / hz + 0.5f) : 0;
}

/* ------------------------------------------------------------------ output */

/* Every message goes through here. Check the space first and send the whole
 * frame or nothing, so the UART never carries half a message. */
static int send_message(const mavlink_message_t *msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
    if (port_tx_free() < len) {
        comp_stats.tx_dropped++;
        return 0;
    }
    port_write(buf, len);
    comp_stats.tx_bytes += len;
    return 1;
}

static void send_heartbeat(void)
{
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack_chan(my_sysid, MY_COMPID, CHAN, &msg, MAV_TYPE_GENERIC,
                                    MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    send_message(&msg);
}

static uint16_t read_distance_cm(uint32_t now_ms)   /* fake sensor: 1 m -> 3 m -> 1 m in 10 s */
{
    uint32_t t = now_ms % 10000;
    return (uint16_t)(t < 5000 ? 100 + t / 25 : 300 - (t - 5000) / 25);
}

static void send_distance(uint32_t now_ms)
{
    mavlink_message_t msg;
    mavlink_msg_distance_sensor_pack_chan(my_sysid, MY_COMPID, CHAN, &msg, now_ms,
                                          10, (uint16_t)params[P_MAX].value,
                                          read_distance_cm(now_ms), MAV_DISTANCE_SENSOR_LASER, 0,
                                          (uint8_t)params[P_ORIENT].value, 0, 0, 0, NULL, 0);
    send_message(&msg);
}

static int send_param(int index)
{
    mavlink_message_t msg;
    mavlink_msg_param_value_pack_chan(my_sysid, MY_COMPID, CHAN, &msg, params[index].name,
                                      params[index].value, MAV_PARAM_TYPE_REAL32,
                                      PARAM_COUNT, (uint16_t)index);
    return send_message(&msg);
}

static void send_message_interval(uint32_t msgid)
{
    int32_t us = -1;                               /* "not sent" */
    if (msgid == MAVLINK_MSG_ID_HEARTBEAT)
        us = 1000000;
    else if (msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR && distance_interval_ms)
        us = (int32_t)distance_interval_ms * 1000;
    mavlink_message_t msg;
    mavlink_msg_message_interval_pack_chan(my_sysid, MY_COMPID, CHAN, &msg, (uint16_t)msgid, us);
    send_message(&msg);
}

static void log_line(const char *fmt, unsigned a, unsigned b, unsigned c, unsigned d)
{
    char line[96];
    snprintf(line, sizeof line, fmt, a, b, c, d);
    port_log(line);
}

/* -------------------------------------------------------------- parameters */

static int find_param(const char *id)            /* id: 16 bytes, maybe not terminated */
{
    for (int i = 0; i < PARAM_COUNT; i++)
        if (strncmp(params[i].name, id, 16) == 0)
            return i;
    return -1;
}

static void apply_param(int index)
{
    if (index == P_RATE)
        distance_interval_ms = default_distance_interval();
}

static void handle_param_message(const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
        mavlink_param_request_list_t req;
        mavlink_msg_param_request_list_decode(msg, &req);
        if (req.target_system == my_sysid && req.target_component == MY_COMPID)
            param_list_next = 0;                 /* sent a few at a time from app_loop() */
        break;
    }
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
        mavlink_param_request_read_t req;
        mavlink_msg_param_request_read_decode(msg, &req);
        if (req.target_system != my_sysid || req.target_component != MY_COMPID)
            break;
        int i = req.param_index >= 0 ? req.param_index : find_param(req.param_id);
        if (i >= 0 && i < PARAM_COUNT)
            send_param(i);
        break;
    }
    case MAVLINK_MSG_ID_PARAM_SET: {
        mavlink_param_set_t set;
        mavlink_msg_param_set_decode(msg, &set);
        if (set.target_system != my_sysid || set.target_component != MY_COMPID)
            break;
        int i = find_param(set.param_id);
        if (i < 0) {
            port_log("PARAM_SET for an unknown name, ignored");
            break;
        }
        float v = set.param_value;
        if (set.param_type == MAV_PARAM_TYPE_REAL32 && !isnan(v) &&
            v >= params[i].min && v <= params[i].max) {
            params[i].value = v;                 /* a real device would also save it to flash */
            apply_param(i);
        } else {
            port_log("PARAM_SET rejected (wrong type or out of range), value kept");
        }
        send_param(i);                           /* always answer: new value, or the old one */
        break;
    }
    }
}

/* ---------------------------------------------------------------- commands */

static uint8_t do_command(uint16_t command, const float p[7])
{
    switch (command) {
    case MAV_CMD_REQUEST_MESSAGE: {
        uint32_t id = (uint32_t)p[0];
        if (id == MAVLINK_MSG_ID_HEARTBEAT || id == MAVLINK_MSG_ID_DISTANCE_SENSOR ||
            id == MAVLINK_MSG_ID_MESSAGE_INTERVAL)
            return MAV_RESULT_ACCEPTED;          /* message sent after the ACK */
        return MAV_RESULT_DENIED;                /* known command, message we don't have */
    }
    case MAV_CMD_SET_MESSAGE_INTERVAL: {
        uint32_t id = (uint32_t)p[0];
        float us = p[1];
        if (id != MAVLINK_MSG_ID_DISTANCE_SENSOR)
            return MAV_RESULT_DENIED;            /* HEARTBEAT stays at 1 Hz */
        if (us < 0)
            distance_interval_ms = 0;            /* -1: stop */
        else if (us == 0)
            distance_interval_ms = default_distance_interval();
        else if (us < 20000)
            return MAV_RESULT_DENIED;            /* faster than 50 Hz: refuse, don't silently clamp */
        else
            distance_interval_ms = (uint32_t)(us / 1000.0f + 0.5f);
        return MAV_RESULT_ACCEPTED;
    }
    default:
        return MAV_RESULT_UNSUPPORTED;
    }
}

static void after_ack(uint16_t command, const float p[7])
{
    if (command != MAV_CMD_REQUEST_MESSAGE)
        return;
    uint32_t id = (uint32_t)p[0];
    if (id == MAVLINK_MSG_ID_HEARTBEAT)
        send_heartbeat();
    else if (id == MAVLINK_MSG_ID_DISTANCE_SENSOR)
        send_distance(port_millis());
    else if (id == MAVLINK_MSG_ID_MESSAGE_INTERVAL)
        send_message_interval((uint32_t)p[1]);
}

static void handle_command(const mavlink_message_t *msg, uint8_t target_system,
                           uint8_t target_component, uint16_t command, const float p[7])
{
    /* Broadcast (component 0) commands are for the autopilot to answer; if every
     * component ACKed them, the sender would get several answers for one command. */
    if (target_system != my_sysid || target_component != MY_COMPID)
        return;

    uint8_t result = do_command(command, p);
    mavlink_message_t ack;
    mavlink_msg_command_ack_pack_chan(my_sysid, MY_COMPID, CHAN, &ack, command, result, 0, 0,
                                      msg->sysid, msg->compid);
    send_message(&ack);
    if (result == MAV_RESULT_ACCEPTED)
        after_ack(command, p);
    log_line("command %u from %u/%u -> result %u", command, msg->sysid, msg->compid, result);
}

/* -------------------------------------------------------------- dispatcher */

static void handle_heartbeat(const mavlink_message_t *msg)
{
    if (msg->compid != MAV_COMP_ID_AUTOPILOT1 ||
        mavlink_msg_heartbeat_get_autopilot(msg) == MAV_AUTOPILOT_INVALID)
        return;                                  /* GCS, other components: not our autopilot */

    autopilot_seen_ms = port_millis();
    if (!autopilot_ok) {
        autopilot_ok = 1;
        my_sysid = msg->sysid;
        log_line("autopilot found: system %u, autopilot type %u, MAVLink %u", msg->sysid,
             mavlink_msg_heartbeat_get_autopilot(msg), msg->magic == MAVLINK_STX ? 2 : 1, 0);
    }
    /* Speak the version the autopilot speaks on this link (e.g. SERIALn_PROTOCOL 1). */
    mavlink_status_t *st = mavlink_get_channel_status(CHAN);
    if (msg->magic == MAVLINK_STX_MAVLINK1)
        st->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    else
        st->flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
}

static void handle_message(const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
        handle_heartbeat(msg);
        break;
    case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(msg, &c);
        float p[7] = {c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7};
        handle_command(msg, c.target_system, c.target_component, c.command, p);
        break;
    }
    case MAVLINK_MSG_ID_COMMAND_INT: {           /* same commands, x/y are integers */
        mavlink_command_int_t c;
        mavlink_msg_command_int_decode(msg, &c);
        float p[7] = {c.param1, c.param2, c.param3, c.param4, (float)c.x, (float)c.y, c.z};
        handle_command(msg, c.target_system, c.target_component, c.command, p);
        break;
    }
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
    case MAVLINK_MSG_ID_PARAM_SET:
        handle_param_message(msg);
        break;
    default:
        break;
    }
}

static void parse_byte(uint8_t c)
{
    mavlink_message_t msg;
    mavlink_status_t status;
    /* mavlink_frame_char() is mavlink_parse_char() that also reports bad frames,
     * so we can tell noise from messages that are simply not in our headers. */
    switch (mavlink_frame_char(CHAN, c, &msg, &status)) {
    case MAVLINK_FRAMING_OK:
        comp_stats.rx_ok++;
        handle_message(&msg);
        break;
    case MAVLINK_FRAMING_BAD_CRC:
        if (mavlink_get_msg_entry(msg.msgid) == NULL) {
            comp_stats.rx_unknown++;              /* no CRC_EXTRA for it: can't check, can't use */
            comp_stats.last_unknown_id = msg.msgid;
        } else {
            comp_stats.rx_bad_crc++;
        }
        break;
    default:
        break;
    }
}

/* -------------------------------------------------------------- main loop */

void app_setup(void)
{
    distance_interval_ms = default_distance_interval();
    port_log("component started, compid 25, waiting for the autopilot");
}

void app_loop(void)
{
    uint8_t rx[64];
    int n;
    while ((n = port_read(rx, sizeof rx)) > 0) {  /* drain everything that arrived */
        comp_stats.rx_bytes += (uint32_t)n;
        for (int i = 0; i < n; i++)
            parse_byte(rx[i]);
    }

    uint32_t now = port_millis();

    if (autopilot_ok && now - autopilot_seen_ms > AUTOPILOT_TIMEOUT_MS) {
        autopilot_ok = 0;                         /* keep sending: the link may come back */
        port_log("autopilot lost: no heartbeat for 3 s");
    }
    if (now - last_heartbeat_ms >= 1000) {
        last_heartbeat_ms = now;
        send_heartbeat();
    }
    if (distance_interval_ms && now - last_distance_ms >= distance_interval_ms) {
        last_distance_ms = now;
        send_distance(now);
    }
    /* One parameter per pass, and only when it fits: a list never floods the link. */
    if (param_list_next >= 0 && port_tx_free() >= MAVLINK_NUM_NON_PAYLOAD_BYTES + 25 &&
        send_param(param_list_next) && ++param_list_next >= PARAM_COUNT)
        param_list_next = -1;

    if (now - last_stats_ms >= STATS_PERIOD_MS) {
        last_stats_ms = now;
        char line[160];
        snprintf(line, sizeof line,
                 "stats: rx %lu B, ok %lu, bad crc %lu, unknown %lu (last id %lu), tx %lu B, dropped %lu, autopilot %s",
                 (unsigned long)comp_stats.rx_bytes, (unsigned long)comp_stats.rx_ok,
                 (unsigned long)comp_stats.rx_bad_crc, (unsigned long)comp_stats.rx_unknown,
                 (unsigned long)comp_stats.last_unknown_id, (unsigned long)comp_stats.tx_bytes,
                 (unsigned long)comp_stats.tx_dropped, autopilot_ok ? "ok" : "not seen");
        port_log(line);
    }
}
