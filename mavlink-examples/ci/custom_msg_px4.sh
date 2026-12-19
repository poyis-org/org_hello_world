#!/bin/bash
# Apply the PX4 side of 自訂 MAVLink 訊息入門 (第五步) to a PX4 v1.17.0 tree.
set -ex
EX="$(cd "$(dirname "$0")/.." && pwd)/custom_msg"
cd "$PX4_DIR"
cp "$EX/mydrone.xml" src/modules/mavlink/mavlink/message_definitions/v1.0/
sed -i 's/^CONFIG_MAVLINK_DIALECT=.*/CONFIG_MAVLINK_DIALECT="mydrone"/' boards/px4/sitl/default.px4board
grep MAVLINK_DIALECT boards/px4/sitl/default.px4board
cp "$EX/BATTERY_MINI.hpp" src/modules/mavlink/streams/BATTERY_MINI.hpp
python3 - <<'PY'
p = "src/modules/mavlink/mavlink_messages.cpp"
s = open(p).read()
s = s.replace('#include "streams/HEARTBEAT.hpp"', '#include "streams/BATTERY_MINI.hpp"\n#include "streams/HEARTBEAT.hpp"', 1)
s = s.replace("static const StreamListItem streams_list[] = {",
              "static const StreamListItem streams_list[] = {\n#if defined(BATTERY_MINI_HPP)\n\tcreate_stream_list_item<MavlinkStreamBatteryMini>(),\n#endif", 1)
open(p, "w").write(s)
PY
git diff --stat
