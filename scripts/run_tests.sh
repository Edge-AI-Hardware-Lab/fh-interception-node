#!/usr/bin/env bash
# run_tests.sh -- runs every self-checking testbench with iverilog.
# fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.

set -u
cd "$(dirname "$0")/.."
ROOT=$(pwd)
RTL=$ROOT/rtl; SIM=$ROOT/sim; HW=$ROOT/hw
OUT=$ROOT/build; LOG=$ROOT/build/logs
mkdir -p "$OUT" "$LOG"
rc=0
SRC="$RTL/p1_pfb_fir.v $RTL/p1_r2sdf_stage.v $RTL/p1_fft128.v $RTL/p1_maglog.v \
     $RTL/p1_detect.v $RTL/p1_segment.v $RTL/p1_hoptrack.v $RTL/p1_axil_csr.v $RTL/p1_top.v"
IV="iverilog -g2012 -Wno-timescale -I$RTL -I$SIM"

run() {
  local name=$1 top=$2 tb=$3 tok=$4; shift 4
  if grep -q readmemh "$tb" && ! ls "$SIM"/stim_*.hex >/dev/null 2>&1; then echo "SKIP  $name (needs the test vectors sim/stim_*.hex)"; return; fi
  if ! $IV -o "$OUT/$name.vvp" -s "$top" "$tb" $SRC > "$LOG/$name.compile.log" 2>&1; then
    echo "FAIL  $name (compile, see build/logs/$name.compile.log)"; rc=1; return
  fi
  ( cd "$SIM" && vvp "$OUT/$name.vvp" "$@" ) > "$LOG/$name.log" 2>&1
  if grep -q "$tok" "$LOG/$name.log"; then echo "PASS  $name"; else echo "FAIL  $name (see build/logs/$name.log)"; rc=1; fi
}

run pfb_fft        tb_pfb_fft        "$SIM/tb_pfb_fft.v"        PFB_FFT_PASS
run axi            tb_axi_wr_align   "$SIM/tb_axi_wr_align.v"   AXI_ALIGN_PASS
run hoptrack       tb_hoptrack       "$SIM/tb_hoptrack.v"       HOPTRACK_PASS
run hoptrack_stale tb_hoptrack_stale "$SIM/tb_hoptrack_stale.v" HOPTRACK_STALE_PASS
for P in 0 1 2; do
  case $P in 0) N=scan;; 1) N=parked;; 2) N=directed;; esac
  run chain_$N tb_p1_chain "$SIM/tb_p1_chain.v" CHAIN_PASS +POL=$P +SETTLE=49 +THRHI=112 +NOREPARK=1 +OUT=$OUT/desc_$N.txt
done
SRC="$SRC $HW/rtl/p1_hw_wrap.v $HW/rtl/p1_afifo.v"
run hw_wrap        tb_p1_hw_wrap     "$HW/sim/tb_p1_hw_wrap.v"  HWWRAP_PASS

if [ $rc -eq 0 ]; then echo ALL_TESTS_PASS; else echo SOME_TESTS_FAILED; fi
exit $rc
