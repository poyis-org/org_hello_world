#!/usr/bin/env bash
# CI: the MCU component examples against PX4 v1.17.0 SITL (SIH quad).
# The component sits on a pseudo-terminal that PX4 opens as a serial port, exactly
# like a TELEM2 cable; gcs_check.py talks only to PX4's GCS port.
set -u
cd "$(dirname "$0")/../mcu"
BIN=$PX4_DIR/build/px4_sitl_default/bin
OUT=${OUT:-/tmp/mcu-out}
mkdir -p "$OUT"
PXM="timeout 20 $BIN/px4-mavlink --instance 0"

start_px4() {
  local log=$1
  mkdir -p "$PX4_DIR/build/px4_sitl_default/rootfs/0"   # PX4 does not create it (the runner in ci/runner.py does the same)
  rm -f "$PX4_DIR"/build/px4_sitl_default/rootfs/0/parameters*.bson "$PX4_DIR"/build/px4_sitl_default/rootfs/0/dataman
  PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim HEADLESS=1 PX4_SIM_SPEED_FACTOR=1 \
    setsid "$BIN/px4" -d -i 0 > "$log" 2>&1 &
  for _ in $(seq 120); do grep -q "Ready for takeoff" "$log" && break; sleep 1; done
  sleep 2
  echo "----- $log (first 25 lines)"; head -25 "$log"
}
stop_all() {
  pkill -INT -f "bin/px4 -d -i 0" || true
  pkill -f "qemu-system-arm" || true
  pkill -f "./component " || true
  pkill -f "./hello_component " || true
  pkill -f socat || true
  sleep 3
  pkill -9 -f "bin/px4 -d -i 0" || true
}
pty_pair() {
  rm -f /tmp/ttyFC /tmp/ttyMCU
  socat -d -d pty,raw,echo=0,link=/tmp/ttyFC pty,raw,echo=0,link=/tmp/ttyMCU 2> "$OUT/socat.log" &
  for _ in $(seq 20); do [ -e /tmp/ttyMCU ] && break; sleep 0.5; done
}
qemu_pty() {   # start the Cortex-M3 firmware, echo the pty that is its UART0
  local elf=$1 log=$2
  rm -f mps2/uart1.log
  qemu-system-arm -M mps2-an385 -display none -monitor none -kernel "$elf" \
    -chardev pty,id=fc -serial chardev:fc -serial file:mps2/uart1.log > "$log" 2>&1 &
  for _ in $(seq 20); do grep -q "redirected to" "$log" && break; sleep 0.5; done
  grep -o "/dev/pts/[0-9]*" "$log" | head -1
}
section() { echo; echo "================ $* ================"; }

section "A: component.c on the PC, PX4 TELEM2 defaults (onboard mode, auto rate, forwarding on)"
start_px4 "$OUT/A_px4.log"
pty_pair
$PXM start -d /tmp/ttyFC -b 57600 -m onboard -r 0 -f
./component /tmp/ttyMCU 57600 2> "$OUT/A_component.log" &
sleep 3
timeout 300 python3 -u gcs_check.py udpin:0.0.0.0:14550 | tee "$OUT/A_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
sleep 10
$PXM status
timeout 20 "$BIN/px4-listener" --instance 0 distance_sensor -i 1 || true
timeout 20 "$BIN/px4-listener" --instance 0 distance_sensor -i 0 || true
timeout 20 "$BIN/px4-param" --instance 0 show MAV_HB_FORW_EN || true
echo "----- component log"; cat "$OUT/A_component.log"
echo "----- px4 log (mavlink lines)"; grep -iE "mavlink|ignore command" "$OUT/A_px4.log" | tail -20
stop_all

section "B: same, but forwarding off on the serial instance (MAV_1_FORWARD = 0, the TELEM2 default)"
start_px4 "$OUT/B_px4.log"
pty_pair
$PXM start -d /tmp/ttyFC -b 57600 -m onboard -r 0
./component /tmp/ttyMCU 57600 2> "$OUT/B_component.log" &
sleep 3
timeout 60 python3 -u gcs_check.py --basic udpin:0.0.0.0:14550 | tee "$OUT/B_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]} (expected to fail: nothing is forwarded)"
echo "----- component log"; cat "$OUT/B_component.log"
stop_all

section "C: beginner/hello_component.c on the PC"
start_px4 "$OUT/C_px4.log"
pty_pair
$PXM start -d /tmp/ttyFC -b 57600 -m onboard -r 0 -f
./hello_component /tmp/ttyMCU 57600 2> "$OUT/C_component.log" &
sleep 3
timeout 200 python3 -u gcs_check.py --basic udpin:0.0.0.0:14550 | tee "$OUT/C_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
echo "----- component log"; cat "$OUT/C_component.log"
stop_all

section "D: component.c on an emulated Cortex-M3 (QEMU mps2-an385), PX4 custom mode"
start_px4 "$OUT/D_px4.log"
PTY=$(qemu_pty mps2/component.elf "$OUT/D_qemu.log")
echo "QEMU UART0 = $PTY"
$PXM start -d "$PTY" -b 57600 -m custom -r 0 -f
sleep 3
timeout 300 python3 -u gcs_check.py udpin:0.0.0.0:14550 | tee "$OUT/D_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
sleep 10
$PXM status
echo "----- firmware UART1 log"; cat mps2/uart1.log
stop_all

section "E: component.c on QEMU, PX4 onboard mode (heavy traffic into the MCU)"
start_px4 "$OUT/E_px4.log"
PTY=$(qemu_pty mps2/component.elf "$OUT/E_qemu.log")
$PXM start -d "$PTY" -b 57600 -m onboard -r 0 -f
sleep 3
timeout 300 python3 -u gcs_check.py udpin:0.0.0.0:14550 | tee "$OUT/E_gcs.log"
echo "gcs_check rc=${PIPESTATUS[0]}"
sleep 10
echo "----- firmware UART1 log"; cat mps2/uart1.log
stop_all
