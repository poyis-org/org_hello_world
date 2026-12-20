#!/usr/bin/env bash
# CI: the Remote ID examples against ArduCopter 4.6.3 SITL.
# rid_module.py on SERIAL2 (a pseudo-terminal), rid_gcs.py on SERIAL0 (tcp:5760).
set -u
cd "$(dirname "$0")/../remoteid"
OUT=${OUT:-/tmp/rid-out}
mkdir -p "$OUT"
AP="$AP_DIR/build/sitl/bin/arducopter"
CHECK="python3 ../ci/rid_check.py"
GCS="python3 -u rid_gcs.py tcp:127.0.0.1:5760"
RC=0
# DID_OPTIONS 1 = EnforceArming; DID_MAVPORT 2 = the transmitter is on SERIAL2
printf 'DID_ENABLE 1\nDID_MAVPORT 2\nDID_OPTIONS 1\nSERIAL2_PROTOCOL 2\nSERIAL2_BAUD 57\n' > /tmp/rid_ap.parm

start_ap() {   # $1 log
  mkdir -p /tmp/apwd && cd /tmp/apwd
  "$AP" --model + --speedup 1 -w --serial2 "uart:/tmp/ttyFC:57600" \
    --defaults "$AP_DIR/Tools/autotest/default_params/copter.parm,/tmp/rid_ap.parm" -I0 > "$1" 2>&1 &
  cd - > /dev/null
  sleep 8
}
stop_all() {
  pkill -TERM -f "rid_module.py" || true
  sleep 1
  pkill -f "arducopter" || true
  pkill -f socat || true
  sleep 3
}
pty_pair() {
  rm -f /tmp/ttyFC /tmp/ttyRID
  socat -d -d pty,raw,echo=0,link=/tmp/ttyFC pty,raw,echo=0,link=/tmp/ttyRID 2> "$OUT/socat.log" &
  for _ in $(seq 20); do [ -e /tmp/ttyRID ] && break; sleep 0.5; done
}
module() {
  local log=$1; shift
  python3 -u rid_module.py /tmp/ttyRID,57600 "$@" > "$log" 2>&1 &
  MODULE_PID=$!
}
stop_module() { kill -TERM "$MODULE_PID" 2>/dev/null; wait "$MODULE_PID" 2>/dev/null; }
section() { echo; echo "================ $* ================"; }
check() { $CHECK "$@" | tee -a "$OUT/checks.txt"; [ "${PIPESTATUS[0]}" -eq 0 ] || RC=1; }

section "A: module on SERIAL2 (ArduRemoteID rules + target filter from the spec), DID_OPTIONS 1, GCS like QGC, then broadcast"
pty_pair
start_ap "$OUT/A_ap.log"
module "$OUT/A_module.log"
$GCS --send none --steps wait:45,arm,forcearm,mode:qgc,wait:10,arm,disarm,wait:2,mode:broadcast,wait:10,arm,disarm,wait:3 \
  > "$OUT/A_gcs.log" 2>&1
stop_module
check A "$OUT/A_module.log" "$OUT/A_gcs.log" \
  "nothing from the GCS yet: refused for BASIC_ID :: R['arm1'] != 'ACCEPTED' and text('OpenDroneID: UA_TYPE required in BasicID')" \
  "forced arm (21196) refused too :: R['forcearm2'] != 'ACCEPTED'" \
  "GCS sees the module's ARM_STATUS (routed) :: 'arm_status' in R.get('rid_1_236', {})" \
  "ArduPilot passed an empty OPERATOR_ID on to the module :: modlog(\"OperatorID type=0 id=''\")" \
  "QGC-style: ArduPilot relays keep target 1/1, the module drops them :: any(k.endswith('from 1/1 to 1/1') for k in S['not_for_me'])" \
  "QGC-style: refused with the module's own reason :: R['arm3'] != 'ACCEPTED' and text('OpenDroneID: ID')" \
  "broadcast: armed :: R['arm4'] == 'ACCEPTED'" \
  "LOCATION from 1/1 about 1 Hz :: 0.8 < src('LOCATION','1/1')['rate_hz'] < 1.2" \
  "SYSTEM_UPDATE from 1/1 about 1 Hz (median gap) :: 0.8 < src('SYSTEM_UPDATE','1/1')['gap_median_s'] < 1.2" \
  "BASIC_ID/SYSTEM/SELF_ID/OPERATOR_ID from 1/1 every ~3 s :: all(2.5 < src(m,'1/1')['gap_median_s'] < 3.5 for m in ('BASIC_ID','SYSTEM','SELF_ID','OPERATOR_ID'))" \
  "broadcast OPERATOR_ID from the GCS was routed to SERIAL2 too :: src('OPERATOR_ID','255/190').get('count',0) > 3" \
  "module ends GOOD_TO_ARM :: S['arm_status']['status'] == 0"
echo "----- module log (tail)"; tail -40 "$OUT/A_module.log"
echo "----- gcs log"; cat "$OUT/A_gcs.log"
stop_all

section "B: stricter module, GCS broadcasts: its error text, losing it, spoofed ARM_STATUS, forced arm"
pty_pair
start_ap "$OUT/B_ap.log"
module "$OUT/B1_module.log" --strict
$GCS --send none --steps mode:broadcast,opid:off,wait:53,arm,opid:on,wait:6,arm,disarm,wait:12,arm,fakearm:on,wait:3,arm,forcearm,fakearm:off,wait:16,arm,disarm,wait:2 \
  > "$OUT/B_gcs.log" 2>&1 &
GPID=$!
sleep 70; stop_module; echo "module stopped at $(date +%T)"
sleep 22; module "$OUT/B2_module.log" --strict; echo "module restarted at $(date +%T)"
wait $GPID
stop_module
check B "$OUT/B1_module.log" "$OUT/B_gcs.log" \
  "module's own reason shows up in ArduPilot's refusal :: R['arm1'] != 'ACCEPTED' and text('OpenDroneID: OP_ID')" \
  "with OPERATOR_ID sent: armed :: R['arm2'] == 'ACCEPTED'" \
  "ArduPilot notices the lost transmitter :: text('ODID: lost transmitter')" \
  "refused while it is gone :: R['arm3'] != 'ACCEPTED' and text('OpenDroneID: ARM_STATUS not available')" \
  "ARM_STATUS GOOD_TO_ARM sent from the GCS link is ignored :: R['arm4'] != 'ACCEPTED'" \
  "forced arm refused as well :: R['forcearm5'] != 'ACCEPTED'" \
  "transmitter back :: text('ODID: transmitter OK')" \
  "armed again :: R['arm6'] == 'ACCEPTED'"
cat "$OUT/B_gcs.log"
stop_all

section "C: ArduRemoteID-like module (no target filter, heartbeat status 0), GCS like QGC; LOCATION.status on the ground and in flight"
pty_pair
start_ap "$OUT/C_ap.log"
module "$OUT/C_module.log" --hb-status 0 --no-target-filter --quiet
$GCS --send qgc --steps wait:45,arm,wait:5,disarm,wait:3,fly:10,wait:3 > "$OUT/C_gcs.log" 2>&1
stop_module
check C "$OUT/C_module.log" "$OUT/C_gcs.log" \
  "armed: QGC-style data accepted, heartbeat status 0 ignored by ArduPilot :: R['arm1'] == 'ACCEPTED'" \
  "took off :: R['max_rel_alt_m'] > 8" \
  "AIRBORNE as soon as it is armed, even on the ground :: S['location_status_seen'][:5] == [1, 2, 1, 2, 1]" \
  "height above takeoff matches :: abs(S['max_height'] - R['max_rel_alt_m']) < 1.5" \
  "LOCATION seconds-after-hour vs SYSTEM_TIME (leap seconds) :: print('    offset', round((S['loc_ts_offset_s'] - R['systime_offset_s'] + 1800) % 3600 - 1800, 2)) or True"
grep -E "LOCATION status|SUMMARY" "$OUT/C_module.log"; cat "$OUT/C_gcs.log"
stop_all

section "D: beginner hello_rid.py"
pty_pair
start_ap "$OUT/D_ap.log"
python3 -u hello_rid.py /tmp/ttyRID,57600 > "$OUT/D_hello.log" 2>&1 &
HPID=$!
$GCS --send qgc --steps wait:45,arm,disarm,wait:3 > "$OUT/D_gcs.log" 2>&1
kill "$HPID"; wait "$HPID" 2>/dev/null
check D "$OUT/D_hello.log" "$OUT/D_gcs.log" \
  "hello_rid joined system 1 :: modlog('autopilot is system 1, joining it as component 236')" \
  "it printed LOCATION from 1/1 :: modlog('1/1 LOCATION')" \
  "it printed the operator ID that ArduPilot passed on :: modlog('1/1 OPERATOR_ID')" \
  "ArduCopter armed with DID_OPTIONS 1 :: R['arm1'] == 'ACCEPTED'"
head -30 "$OUT/D_hello.log"; cat "$OUT/D_gcs.log"
stop_all

exit $RC
