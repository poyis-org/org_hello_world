/* hello_component.c: the smallest useful MAVLink component.
 *
 * A downward rangefinder that sits on a flight controller's TELEM port:
 *   1. parses every byte that arrives on the UART,
 *   2. sends HEARTBEAT once a second, so the autopilot and the GCS know it exists,
 *   3. sends DISTANCE_SENSOR ten times a second (the autopilot uses the reading),
 *   4. answers COMMAND_LONG addressed to it with a COMMAND_ACK.
 *
 * It uses only port.h (UART + millisecond clock), so the same file runs on a PC
 * serial port (port_posix.c) and on a microcontroller.
 */
#include <stdio.h>

#define MAVLINK_COMM_NUM_BUFFERS 1  /* one UART, one parser: saves RAM on small MCUs */
#include "common/mavlink.h"         /* c_library_v2, same revision as PX4 v1.17.0 */
#include "port.h"

#define MY_COMPID MAV_COMP_ID_USER1 /* 25: a component ID for your own devices */

static uint8_t my_sysid = 1;        /* replaced by the autopilot's system ID once we hear it */
static int autopilot_known = 0;
static uint32_t last_heartbeat_ms, last_distance_ms;

/* Pack once, then hand the whole frame to the UART, or nothing at all:
 * half a frame on the wire is worse than a missing one. */
static void send_message(const mavlink_message_t *msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
    if (port_tx_free() >= len)
        port_write(buf, len);
}

static void send_heartbeat(void)
{
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack_chan(my_sysid, MY_COMPID, MAVLINK_COMM_0, &msg,
                                    MAV_TYPE_GENERIC,        /* there is no "rangefinder" type */
                                    MAV_AUTOPILOT_INVALID,   /* "I am not an autopilot" */
                                    0, 0, MAV_STATE_ACTIVE);
    send_message(&msg);
}

/* A fake reading: 1.00 m to 3.00 m and back every 10 seconds.
 * On real hardware, read your sensor here instead. */
static uint16_t read_distance_cm(uint32_t now_ms)
{
    uint32_t t = now_ms % 10000;
    return (uint16_t)(t < 5000 ? 100 + t / 25 : 300 - (t - 5000) / 25);
}

static void send_distance(uint32_t now_ms)
{
    mavlink_message_t msg;
    mavlink_msg_distance_sensor_pack_chan(my_sysid, MY_COMPID, MAVLINK_COMM_0, &msg,
                                          now_ms,                      /* time_boot_ms */
                                          10, 400,                     /* min, max [cm] */
                                          read_distance_cm(now_ms),    /* current [cm] */
                                          MAV_DISTANCE_SENSOR_LASER,
                                          0,                           /* sensor id */
                                          MAV_SENSOR_ROTATION_PITCH_270, /* facing down */
                                          0, 0, 0, NULL, 0);           /* covariance, fov, q, quality unknown */
    send_message(&msg);
}

static void handle_command(const mavlink_message_t *msg)
{
    mavlink_command_long_t cmd;
    mavlink_msg_command_long_decode(msg, &cmd);

    /* Commands for the autopilot or another component pass by on the same wire.
     * Only answer the ones addressed to us, or two devices would ACK the same command. */
    if (cmd.target_system != my_sysid || cmd.target_component != MY_COMPID)
        return;

    uint8_t result = MAV_RESULT_UNSUPPORTED;
    uint32_t wanted = (uint32_t)cmd.param1;
    if (cmd.command == MAV_CMD_REQUEST_MESSAGE)
        result = (wanted == MAVLINK_MSG_ID_HEARTBEAT || wanted == MAVLINK_MSG_ID_DISTANCE_SENSOR)
                     ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;

    mavlink_message_t ack;
    mavlink_msg_command_ack_pack_chan(my_sysid, MY_COMPID, MAVLINK_COMM_0, &ack,
                                      cmd.command, result, 0, 0,
                                      msg->sysid, msg->compid); /* back to whoever asked */
    send_message(&ack);

    if (result == MAV_RESULT_ACCEPTED) {     /* ACK first, then the requested message */
        if (wanted == MAVLINK_MSG_ID_HEARTBEAT)
            send_heartbeat();
        else
            send_distance(port_millis());
    }

    char line[80];
    snprintf(line, sizeof line, "command %u from %u/%u -> result %u",
             cmd.command, msg->sysid, msg->compid, result);
    port_log(line);
}

static void handle_message(const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
        /* The autopilot is the component 1 that says it is an autopilot.
         * Use its system ID: all components on one vehicle share it. */
        if (msg->compid == MAV_COMP_ID_AUTOPILOT1 &&
            mavlink_msg_heartbeat_get_autopilot(msg) != MAV_AUTOPILOT_INVALID && !autopilot_known) {
            autopilot_known = 1;
            my_sysid = msg->sysid;
            char line[64];
            snprintf(line, sizeof line, "autopilot found: system %u, autopilot type %u",
                     msg->sysid, mavlink_msg_heartbeat_get_autopilot(msg));
            port_log(line);
        }
        break;
    case MAVLINK_MSG_ID_COMMAND_LONG:
        handle_command(msg);
        break;
    default:
        break;                               /* everything else is not for us */
    }
}

void app_setup(void)
{
    port_log("hello_component started");
}

void app_loop(void)
{
    uint8_t rx[64];
    int n = port_read(rx, sizeof rx);
    for (int i = 0; i < n; i++) {
        mavlink_message_t msg;
        mavlink_status_t status;
        if (mavlink_parse_char(MAVLINK_COMM_0, rx[i], &msg, &status))
            handle_message(&msg);
    }

    uint32_t now = port_millis();
    if (now - last_heartbeat_ms >= 1000) {   /* unsigned subtraction survives the wrap */
        last_heartbeat_ms = now;
        send_heartbeat();
    }
    if (now - last_distance_ms >= 100) {
        last_distance_ms = now;
        send_distance(now);
    }
}
