#!/usr/bin/env bash
# CI: the Remote ID examples against PX4 v1.17.0 SITL (SIH quad).
# rid_module.py sits on a pseudo-terminal that PX4 opens as a serial port (like TELEM2);
# rid_gcs.py talks to PX4's GCS port udp 14550.
set -u
cd "$(dirname "$0")/../remoteid"
BIN=$PX4_DIR/build/px4_sitl_default/bin
OUT=${OUT:-/tmp/rid-out}
CHECK="python3 ../ci/rid_check.py"
mkdir -p "$OUT"
PXM="timeout 20 $BIN/px4-mavlink --instance 0"
PARAM="timeout 20 $BIN/px4-param --instance 0"
GCS="python3 -u rid_gcs.py udpin:0.0.0.0:14550"
RC=0

start_px4() {
  local log=$1
  mkdir -p "$PX4_DIR/build/px4_sitl_default/rootfs/0"
  rm -f "$PX4_DIR"/build/px4_sitl_default/rootfs/0/parameters*.bson "$PX4_DIR"/build/px4_sitl_default/rootfs/0/dataman
  PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim HEADLESS=1 PX4_SIM_SPEED_FACTOR=1 \
    setsid "$BIN/px4" -d -i 0 > "$log" 2>&1 &
  for _ in $(seq 120); do grep -q "Ready for takeoff" "$log" && break; sleep 1; done
  sleep 2
}
stop_all() {
  pkill -TERM -f "rid_module.py" || true
  sleep 1
  pkill -INT -f "bin/px4 -d -i 0" || true
  pkill -f socat || true
  sleep 3
  pkill -9 -f "bin/px4 -d -i 0" || true
}
pty_pair() {
  rm -f /tmp/ttyFC /tmp/ttyRID
  socat -d -d pty,raw,echo=0,link=/tmp/ttyFC pty,raw,echo=0,link=/tmp/ttyRID 2> "$OUT/socat.log" &
  for _ in $(seq 20); do [ -e /tmp/ttyRID ] && break; sleep 0.5; done
}
telem2() {   # like the PX4 Remote ID page: MAV_1_MODE Normal, MAV_1_RATE 0, MAV_1_FORWARD 1
  pty_pair
  $PXM start -d /tmp/ttyFC -b 57600 -r 0 -f   # no -m: Normal is the default ("-m normal" is not a valid name)
}
module() {   # $1 log, rest: rid_module.py options
  local log=$1; shift
  python3 -u rid_module.py /tmp/ttyRID,57600 "$@" > "$log" 2>&1 &
  MODULE_PID=$!
}
stop_module() { kill -TERM "$MODULE_PID" 2>/dev/null; wait "$MODULE_PID" 2>/dev/null; }
section() { echo; echo "================ $* ================"; }
check() { $CHECK "$@" | tee -a "$OUT/checks.txt"; [ "${PIPESTATUS[0]}" -eq 0 ] || RC=1; }

section "A: module (heartbeat STANDBY) on TELEM2, COM_ARM_ODID 2, GCS sends like QGC, then broadcast"
start_px4 "$OUT/A_px4.log"
$PARAM set COM_ARM_ODID 2
telem2
module "$OUT/A_module.log" --request-basic-id
$GCS --send qgc --steps wait:20,arm,disarm,wait:2,mode:broadcast,wait:12 > "$OUT/A_gcs.log" 2>&1
stop_module
$PXM status | tee "$OUT/A_mavlink_status.txt" | head -60
check A "$OUT/A_module.log" "$OUT/A_gcs.log" \
  "module learned system ID 1 :: S['sysid'] == 1" \
  "LOCATION from PX4 1/1 at least 0.5 Hz :: src('LOCATION','1/1')['rate_hz'] > 0.5" \
  "SYSTEM from PX4 1/1 (operator = home) :: src('SYSTEM','1/1').get('count',0) > 5" \
  "BASIC_ID only after SET_MESSAGE_INTERVAL, accepted :: S['basic_id_ack'] == 0 and src('BASIC_ID','1/1').get('count',0) > 3" \
  "GCS sees module HEARTBEAT and ARM_STATUS (forwarded) :: 'arm_status' in R.get('rid_1_236', {})" \
  "arming accepted with COM_ARM_ODID 2 :: R['arm1'] == 'ACCEPTED'" \
  "QGC-style messages (target 1/1) never reached the module :: not S['not_for_me']" \
  "broadcast OPERATOR_ID from the GCS reached the module :: src('OPERATOR_ID','255/190').get('count',0) > 3" \
  "broadcast BASIC_ID from the GCS reached the module :: src('BASIC_ID','255/190').get('count',0) > 3"
echo "----- px4 log, mavlink lines"; grep -iE "mavlink|invalid" "$OUT/A_px4.log" | tail -15
echo "----- module log (tail)"; tail -25 "$OUT/A_module.log"
echo "----- gcs log"; cat "$OUT/A_gcs.log"
stop_all

section "B: module heartbeat system_status 0 (MAV_STATE_UNINIT, what ArduRemoteID sends)"
start_px4 "$OUT/B_px4.log"
$PARAM set COM_ARM_ODID 2
telem2
module "$OUT/B_module.log" --hb-status 0 --force-good
$GCS --steps wait:12,arm,forcearm,wait:2 > "$OUT/B_gcs.log" 2>&1
stop_module
check B "$OUT/B_module.log" "$OUT/B_gcs.log" \
  "arming refused :: R['arm1'] != 'ACCEPTED'" \
  "PX4 says not ready :: text('Open Drone ID system not ready')" \
  "forced arm (21196) over MAVLink refused too :: R['forcearm2'] != 'ACCEPTED'" \
  "even though ARM_STATUS said GOOD_TO_ARM :: R.get('rid_1_236', {}).get('arm_status') == 0"
cat "$OUT/B_gcs.log"
stop_all

section "C: no module at all; COM_ARM_ODID 2, then 1"
start_px4 "$OUT/C_px4.log"
$PARAM set COM_ARM_ODID 2
$GCS --steps wait:5,arm,wait:2 > "$OUT/C1_gcs.log" 2>&1
$PARAM set COM_ARM_ODID 1
$GCS --steps wait:3,arm,disarm,wait:2 > "$OUT/C2_gcs.log" 2>&1
check C1 none "$OUT/C1_gcs.log" \
  "COM_ARM_ODID 2: refused :: R['arm1'] != 'ACCEPTED'" \
  "COM_ARM_ODID 2: says missing :: text('Open Drone ID system missing')"
check C2 none "$OUT/C2_gcs.log" \
  "COM_ARM_ODID 1: armed anyway :: R['arm1'] == 'ACCEPTED'"
cat "$OUT/C1_gcs.log" "$OUT/C2_gcs.log"
stop_all

section "D: module stops for 15 s, then comes back"
start_px4 "$OUT/D_px4.log"
$PARAM set COM_ARM_ODID 2
telem2
module "$OUT/D1_module.log" --force-good
$GCS --steps wait:10,arm,disarm,wait:10,arm,wait:14,arm,disarm,wait:2 > "$OUT/D_gcs.log" 2>&1 &
GPID=$!
sleep 16; stop_module; echo "module stopped at $(date +%T)"
sleep 15; module "$OUT/D2_module.log" --force-good; echo "module restarted at $(date +%T)"
wait $GPID
stop_module
check D none "$OUT/D_gcs.log" \
  "armed while the module ran :: R['arm1'] == 'ACCEPTED'" \
  "PX4 reports the module lost :: text('Remote ID system lost')" \
  "arming refused while it is gone :: R['arm2'] != 'ACCEPTED'" \
  "PX4 reports it regained :: text('Remote ID system regained')" \
  "armed again :: R['arm3'] == 'ACCEPTED'"
cat "$OUT/D_gcs.log"
stop_all

section "E: module uses another system ID (42)"
start_px4 "$OUT/E_px4.log"
$PARAM set COM_ARM_ODID 2
telem2
module "$OUT/E_module.log" --sysid 42 --force-good
$GCS --steps wait:10,arm,wait:2 > "$OUT/E_gcs.log" 2>&1
stop_module
check E "$OUT/E_module.log" "$OUT/E_gcs.log" \
  "heartbeat from 42/236 is ignored: refused :: R['arm1'] != 'ACCEPTED'" \
  "PX4 still says missing :: text('Open Drone ID system missing')"
cat "$OUT/E_gcs.log"
stop_all

section "F: fly (takeoff to MIS_TAKEOFF_ALT, land) and watch LOCATION.status"
start_px4 "$OUT/F_px4.log"
$PARAM set COM_ARM_ODID 2
telem2
module "$OUT/F_module.log" --force-good --quiet
$GCS --steps wait:25,fly:5,wait:3 > "$OUT/F_gcs.log" 2>&1
stop_module
check F "$OUT/F_module.log" "$OUT/F_gcs.log" \
  "took off :: R['max_rel_alt_m'] > 1.5" \
  "status went ground -> airborne -> ground :: S['location_status_seen'][:3] == [1, 2, 1]" \
  "height above takeoff reached about the flight altitude :: abs(S['max_height'] - R['max_rel_alt_m']) < 1.5"
grep -E "LOCATION status|SUMMARY" "$OUT/F_module.log"; cat "$OUT/F_gcs.log"
stop_all

section "G: beginner hello_rid.py"
start_px4 "$OUT/G_px4.log"
$PARAM set COM_ARM_ODID 2
telem2
python3 -u hello_rid.py /tmp/ttyRID,57600 > "$OUT/G_hello.log" 2>&1 &
HPID=$!
$GCS --send broadcast --steps wait:12,arm,disarm,wait:3 > "$OUT/G_gcs.log" 2>&1
kill "$HPID"; wait "$HPID" 2>/dev/null
check G "$OUT/G_hello.log" "$OUT/G_gcs.log" \
  "hello_rid joined system 1 :: modlog('autopilot is system 1, joining it as component 236')" \
  "it printed LOCATION from 1/1 :: modlog('1/1 LOCATION')" \
  "it printed the GCS's broadcast OPERATOR_ID :: modlog('255/190 OPERATOR_ID')" \
  "PX4 armed with COM_ARM_ODID 2 :: R['arm1'] == 'ACCEPTED'"
head -30 "$OUT/G_hello.log"; cat "$OUT/G_gcs.log"
stop_all

exit $RC
