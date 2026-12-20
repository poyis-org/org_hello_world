#!/usr/bin/env bash
# CI: the MCU component examples against ArduCopter 4.6.3 SITL.
# The component is on SERIAL2 (a pseudo-terminal), gcs_check.py on SERIAL0 (tcp:5760).
set -u
cd "$(dirname "$0")/../mcu"
OUT=${OUT:-/tmp/mcu-out}
mkdir -p "$OUT"
AP="$AP_DIR/build/sitl/bin/arducopter"

start_ap() {   # $1 log, $2 serial2 device, $3 extra parm file
  mkdir -p /tmp/apwd && cd /tmp/apwd
  "$AP" --model + --speedup 1 -w --serial2 "uart:$2:57600" \
    --defaults "$AP_DIR/Tools/autotest/default_params/copter.parm,$3" -I0 > "$1" 2>&1 &
  cd - > /dev/null
  sleep 10
}
stop_all() {
  pkill -f "arducopter" || true
  pkill -f "qemu-system-arm" || true
  pkill -f "./component " || true
  pkill -f socat || true
  sleep 3
}
pty_pair() {
  rm -f /tmp/ttyFC /tmp/ttyMCU
  socat -d -d pty,raw,echo=0,link=/tmp/ttyFC pty,raw,echo=0,link=/tmp/ttyMCU 2> "$OUT/socat.log" &
  for _ in $(seq 20); do [ -e /tmp/ttyMCU ] && break; sleep 0.5; done
}
section() { echo; echo "================ $* ================"; }
printf 'RNGFND1_TYPE 10\nRNGFND1_ORIENT 25\nSERIAL2_PROTOCOL 2\nSERIAL2_BAUD 57\n' > /tmp/mcu_v2.parm
printf 'RNGFND1_TYPE 10\nRNGFND1_ORIENT 25\nSERIAL2_PROTOCOL 1\nSERIAL2_BAUD 57\n' > /tmp/mcu_v1.parm

params() {
python3 - <<'PY'
from pymavlink import mavutil
m = mavutil.mavlink_connection('tcp:127.0.0.1:5760', source_system=255, source_component=191)
m.wait_heartbeat(timeout=20)
for name in ('RNGFND1_TYPE', 'RNGFND1_ORIENT', 'RNGFND1_MIN_CM', 'RNGFND1_MAX_CM', 'SERIAL2_PROTOCOL', 'SERIAL2_BAUD', 'SERIAL2_OPTIONS', 'SR2_EXTRA1', 'SR2_POSITION'):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=5)
    print('PARAM', name, None if msg is None else msg.param_value)
m.mav.command_long_send(1, 1, 511, 0, 173, 500000, 0, 0, 0, 0, 0)
r = [m.recv_match(type='RANGEFINDER', blocking=True, timeout=3) for _ in range(3)]
print('RANGEFINDER', [(x.distance, x.voltage) if x else None for x in r])
PY
}

section "A: component.c on the PC, SERIAL2 MAVLink 2"
pty_pair
start_ap "$OUT/A_ap.log" /tmp/ttyFC /tmp/mcu_v2.parm
./component /tmp/ttyMCU 57600 2> "$OUT/A_component.log" &
sleep 3
timeout 300 python3 -u gcs_check.py tcp:127.0.0.1:5760 | tee "$OUT/A_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
params
sleep 8
echo "----- component log"; cat "$OUT/A_component.log"
stop_all

section "B: component.c on the PC, SERIAL2_PROTOCOL 1 (MAVLink 1)"
pty_pair
start_ap "$OUT/B_ap.log" /tmp/ttyFC /tmp/mcu_v1.parm
./component /tmp/ttyMCU 57600 2> "$OUT/B_component.log" &
sleep 3
timeout 300 python3 -u gcs_check.py tcp:127.0.0.1:5760 | tee "$OUT/B_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
sleep 8
echo "----- component log"; cat "$OUT/B_component.log"
stop_all

section "C: component.c on an emulated Cortex-M3 (QEMU mps2-an385), SERIAL2 MAVLink 2"
rm -f mps2/uart1.log
qemu-system-arm -M mps2-an385 -display none -monitor none -kernel mps2/component.elf \
  -chardev pty,id=fc -serial chardev:fc -serial file:mps2/uart1.log > "$OUT/C_qemu.log" 2>&1 &
for _ in $(seq 20); do grep -q "redirected to" "$OUT/C_qemu.log" && break; sleep 0.5; done
PTY=$(grep -o "/dev/pts/[0-9]*" "$OUT/C_qemu.log" | head -1)
echo "QEMU UART0 = $PTY"
start_ap "$OUT/C_ap.log" "$PTY" /tmp/mcu_v2.parm
timeout 300 python3 -u gcs_check.py tcp:127.0.0.1:5760 | tee "$OUT/C_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
sleep 8
echo "----- firmware UART1 log"; cat mps2/uart1.log
stop_all
