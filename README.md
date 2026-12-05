# fh-interception-node

Real-time interception node for the frequency-hopping control links of drones. The node channelizes a 50 MHz band into 128 channels, detects and segments the bursts in every channel, groups them into links with a hop tracker and reports each burst as a time-stamped descriptor (start, end, center frequency, bandwidth, peak power, clock and sample stamps), so that the descriptors of several nodes around a protected site can be fused to locate the operator.

This repository holds the RTL of the node, its self-checking testbenches, the board wrapper and the control software used for the hardware experiments.

## Architecture

```
complex samples, 50 MS/s (32-bit AXI4-Stream, {Q, I} int16)
  -> p1_pfb_fir     128-channel polyphase filter bank, 8 taps per branch, folded 2 to 1
  -> p1_fft128      128-point radix-2 single-path delay-feedback FFT (bin k = channel k)
  -> p1_maglog      channel power in the log domain (Q6.4, 0.188 dB per count)
  -> p1_detect      per-channel noise floor and hysteresis threshold
  -> p1_segment     bursts as (start, end, fc, bw) descriptors
  -> p1_hoptrack    link table and the scan, parked and detection-directed window policies
descriptors (4 x 32-bit AXI4-Stream beats)
```

`p1_axil_csr` holds the control and status registers (AXI4-Lite). On the board, `p1_hw_wrap` places the node between a replay source (memory to node DMA) and the live receive path of an AD9361 transceiver (through the dual-clock FIFO `p1_afifo`), adds the clock and sample stamps to every descriptor and writes the descriptors back to memory.

## Measured results

| Quantity | Value |
|---|---|
| Channels, spacing | 128, 390.625 kHz at 50 MS/s |
| Rejection of a signal centered in another channel | 78.86 dB |
| Resources of the node (XCZU15EG) | 6,816 LUTs, 3,197 FFs, 8 block RAMs (18 kb), 30 DSP slices |
| Dynamic power of the node at 110 MHz | 0.116 W |
| Sustained input rate on the board (1 h) | 55.0 MS/s |
| Descriptor latency after the last sample of a burst (board) | 25.8 us |
| False descriptors in a quiet band (board, 1 h) | 0.0106 per second |
| Over-the-air detection of an independent hopping emitter at 1 m | 95.2 % of the bursts |
| Detection on public recordings of four drone controllers | 97.9 % of the bursts |
| Probability of intercept of a plain scan over four window positions (simulation, dwells of 3.07 and 10.73 ms) | at least 90.5 % |

## Folders

| Folder | Contents |
|---|---|
| `rtl/` | Node RTL (Verilog) and the coefficient and twiddle ROMs included by the RTL |
| `sim/` | Self-checking testbenches (bin map, registers, hop tracker, stale links, whole node) |
| `hw/rtl/` | Board wrapper and dual-clock FIFO |
| `hw/sim/` | Testbench of the board wrapper against the bare node (replay path, live path with gaps, descriptor stamps) |
| `hw/sw/` | Control program `p1ctl`, its register access and test waveform code, the AD9361 platform layer and the board run script |
| `scripts/` | `run_tests.sh`, which runs every testbench |

## Running the testbenches

Requires Icarus Verilog 12 or newer.

```
bash scripts/run_tests.sh
```

The script compiles and runs the register, hop tracker and stale-link testbenches, which carry their own stimulus. Each one prints its own PASS or FAIL verdict, and the script ends with `ALL_TESTS_PASS` when all of them pass. The bin-map, whole-node and board wrapper testbenches read their stimulus from `sim/stim_binsweep.hex` and `sim/stim_scene.hex`, which are not included, and the script reports them as SKIP. Logs go to `build/`.

## Board software

`p1ctl` runs on the processing system of the board (aarch64 Linux, as root, through `/dev/mem`). It builds against the Analog Devices no-OS AD9361 driver (release 2019_R1), which is not included here.

1. From the no-OS tree take `ad9361.c`, `ad9361.h`, `ad9361_api.c`, `ad9361_api.h`, `ad9361_conv.c`, `util.c`, `util.h`, `common.h`, `config.h`, and from `platform_linux/` take `adc_core.c`, `adc_core.h`, `dac_core.c`, `dac_core.h`, `platform.h`.
2. Use `hw/sw/platform_p1/platform.c` and `parameters.h` in place of the platform_linux versions. In `adc_core.c`, open `/dev/mem` with `O_SYNC` and map the radio core at its physical address instead of `/dev/uio0`.
3. Make `radio_p1.c` from the no-OS example `main.c` with its `main()` removed, followed by `hw/sw/radio_p1_tail.c`.
4. Compile everything with the files in `hw/sw/`:

```
aarch64-linux-gnu-gcc -O2 -Wall -DLINUX_PLATFORM -I. -Iplatform_p1 -static -o p1ctl *.c platform_p1/*.c -lm
```

`run_p1_board.sh STEP` runs one experiment with the bitstream, `p1ctl` and the scene files in the same folder. The steps are `load` (configure the programmable logic), `bitexact` (replay both scenes once and dump the descriptors for comparison with simulation), `rate` (sustained input rate), `e1` (one-hour replay), `e3` (local oscillator relock timing), `e7a` and its variants (hopping test bursts over a cable), `falarm` and its variants (false-alarm runs with the transmitter silent) and `ota_rx` (over-the-air reception).

## Not included

The Analog Devices HDL reference design for the AD9361 (radio interface core, DMAs and block design) and the no-OS driver, which are available from Analog Devices under their own licenses, the bitstream, the embedded Linux image, the stimulus files of the bin-map, whole-node and board wrapper testbenches, and the public drone controller recordings, which are available from their original source.

## License

PolyForm Noncommercial License 1.0.0 (see `LICENSE` and `NOTICE`). Research, teaching and other noncommercial use is permitted. Commercial use requires a separate agreement with the authors.

## Contact

Jose Ilton de Oliveira Filho, joseilton.deoliveirafilho@ku.ac.ae
