#!/bin/sh
# run_p1_board.sh -- runs the board experiments (load, replay, rate, retune, hopping test, false alarms, over the air).
# fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

set -u
D=$(cd "$(dirname "$0")" && pwd)
MHZ=${MHZ:-$(ls "$D"/p1hw_*.bit.bin 2>/dev/null | head -1 | sed 's/.*p1hw_\([0-9]*\)\.bit\.bin/\1/')}
[ -n "$MHZ" ] || { echo "no p1hw_<MHZ>.bit.bin next to this script"; exit 1; }
R=$D/results/$(date +%Y%m%d_%H%M%S)_$1
mkdir -p "$R"
FNODE=$(cat "$D/node_hz.txt" 2>/dev/null || echo "${MHZ}e6")
P() { c=$1; shift; "$D/p1ctl" "$c" --fnode "$FNODE" "$@"; }
CFG=${CFG:-main}
case "$CFG" in
  main) NODEOPTS="--settle 49 --norepark"; RSUF="";;
  base) NODEOPTS="--settle 8"; RSUF="_base";;
  *) echo "CFG must be main or base"; exit 2;;
esac
Q() { c=$1; shift; "$D/p1ctl" "$c" --fnode "$FNODE" $NODEOPTS "$@"; }
echo "CFG=$CFG node options: $NODEOPTS"
exec > "$R/console.log" 2>&1

case "$1" in
load)
  cp "$D/p1hw_${MHZ}.bit.bin" /lib/firmware/ || exit 1
  echo 0 > /sys/class/fpga_manager/fpga0/flags
  echo "p1hw_${MHZ}.bit.bin" > /sys/class/fpga_manager/fpga0/firmware
  echo "fpga0 state: $(cat /sys/class/fpga_manager/fpga0/state)"
  P status
  P spi 0x037
  cat /proc/iomem | grep -i -E "System RAM|reserved|cma" > "$R/iomem.txt"
  ls /dev/dma_heap/ > "$R/dma_heaps.txt" 2>&1
  grep -i -E "Hugepages_Total|CmaTotal|CmaFree" /proc/meminfo >> "$R/dma_heaps.txt"
  ;;
bitexact)
  for s in short full; do
    n=$(wc -l < "$D/desc_ref_${s}${RSUF}.hex"); k=$(( (n + 1) / 2 ))
    PS=$(printf '%d' 0x$(sed -n "${k}p" "$D/desc_ref_${s}${RSUF}.hex" | cut -c17-24))
    Q replay "$D/scene_$s.hex" --once --probe "$PS" --out "$R/desc_$s.bin"
  done ;;
rate)
  Q replay "$D/scene_full.hex" --secs 60 --out "$R/desc_rate.bin" ;;
e3)
  P retune --f1 2.42e9 --f2 2.46e9 --n 500 --out "$R/e3_vcocal.csv"
  P retune --f1 2.42e9 --f2 2.46e9 --n 500 --fastlock --out "$R/e3_fastlock.csv" ;;
e7a)
  Q hop --secs 60 --txatt 50 --gain 20 --win 0 --out "$R/e7a_win0"
  Q hop --secs 60 --txatt 50 --gain 20 --win 2 --pol 2 --out "$R/e7a_win2_dir" ;;
e7a_dc)
  Q hop --secs 60 --txatt 50 --gain 20 --win 0 --span 38e6 --out "$R/e7a_dc_win0" ;;
e7a_ramp)
  TA=${TXATT:-50}
  [ "${TA%.*}" -ge 50 ] || { echo "TXATT $TA below 50 dB refused"; exit 1; }
  Q hop --secs 60 --txatt "$TA" --gain 20 --win 0 --span 38e6 --ramp-us 2 --out "$R/e7a_ramp_win0" ;;
e7a_fix)
  TA=${TXATT:-50}
  [ "${TA%.*}" -ge 50 ] || { echo "TXATT $TA below 50 dB refused"; exit 1; }
  Q hop --secs 60 --txatt "$TA" --gain 20 --win 0 --pol 1 --span 38e6 --ramp-us 2 --out "$R/e7a_fix_win0" ;;
e7a_ant)
  Q hop --secs 60 --txatt 30 --gain 40 --win 0 --out "$R/e7a_ant_win0"
  Q hop --secs 60 --txatt 30 --gain 40 --win 2 --pol 2 --out "$R/e7a_ant_win2_dir" ;;
e1)
  nohup "$D/p1ctl" replay --fnode "$FNODE" $NODEOPTS "$D/scene_full.hex" --secs 3600 --out "$R/desc_e1.bin" > "$R/e1_status.log" 2>&1 &
  echo "one-hour replay started pid $! -> $R/e1_status.log" ;;
falarm)
  nohup "$D/p1ctl" live --fnode "$FNODE" $NODEOPTS --secs 3600 --gain 30 --out "$R/desc_noise.bin" > "$R/falarm_status.log" 2>&1 &
  echo "false-alarm run started pid $! -> $R/falarm_status.log" ;;
falarm_fix)
  nohup "$D/p1ctl" live --fnode "$FNODE" $NODEOPTS --win 0 --pol 1 --gain 20 --secs 3600 --out "$R/desc_noise.bin" > "$R/falarm_status.log" 2>&1 &
  echo "false-alarm run (final config) started pid $! -> $R/falarm_status.log" ;;
falarm_lo)
  [ -n "${LO:-}" ] || { echo "LO=<Hz> required"; exit 2; }
  nohup "$D/p1ctl" live --fnode "$FNODE" $NODEOPTS --lo "$LO" --win 0 --pol 1 --gain 20 --secs "${SECS:-3600}" --out "$R/desc_noise.bin" > "$R/falarm_status.log" 2>&1 &
  echo "false-alarm run LO $LO for ${SECS:-3600} s started pid $! -> $R/falarm_status.log" ;;
ota_rx)
  [ -n "${LO:-}" ] || { echo "LO=<Hz> required"; exit 2; }
  nohup "$D/p1ctl" live --fnode "$FNODE" $NODEOPTS --lo "$LO" --win 0 --pol 1 --gain "${GAIN:-20}" --secs "${SECS:-60}" --out "$R/desc_ota.bin" > "$R/ota_status.log" 2>&1 &
  echo "ota_rx LO $LO gain ${GAIN:-20} for ${SECS:-60} s started pid $! -> $R/ota_status.log" ;;
*)
  echo "unknown step $1"; exit 2 ;;
esac
echo "STEP_DONE $1 -> $R"
