#ifndef BATTERY_MINI_HPP
#define BATTERY_MINI_HPP

#include <uORB/topics/battery_status.h>

class MavlinkStreamBatteryMini : public MavlinkStream
{
public:
    static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamBatteryMini(mavlink); }

    static constexpr const char *get_name_static() { return "BATTERY_MINI"; }
    static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_BATTERY_MINI; }

    const char *get_name() const override { return get_name_static(); }
    uint16_t get_id() override { return get_id_static(); }

    unsigned get_size() override
    {
        return MAVLINK_MSG_ID_BATTERY_MINI_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;
    }

private:
    explicit MavlinkStreamBatteryMini(Mavlink *mavlink) : MavlinkStream(mavlink) {}

    uORB::Subscription _battery_sub{ORB_ID(battery_status)};

    bool send() override
    {
        battery_status_s bat;

        if (!_battery_sub.update(&bat)) {
            return false;
        }

        mavlink_battery_mini_t msg{};
        msg.id = bat.id;
        msg.remaining = bat.connected ? (uint8_t)roundf(bat.remaining * 100.f) : UINT8_MAX;
        msg.temperature = (bat.connected && PX4_ISFINITE(bat.temperature))
                          ? (int16_t)(bat.temperature * 100.f) : INT16_MAX;

        mavlink_msg_battery_mini_send_struct(_mavlink->get_channel(), &msg);
        return true;
    }
};

#endif // BATTERY_MINI_HPP
